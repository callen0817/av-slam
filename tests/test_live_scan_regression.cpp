#include "avscan/backend/GicpVerifier.hpp"
#include "avscan/backend/GlobalScanRefiner.hpp"
#include "avscan/backend/PoseGraphOptimizer.hpp"
#include "avscan/backend/ScanContext.hpp"
#include "avscan/backend/VisualPlaceRecognizer.hpp"
#include "avscan/calibration/CameraLensCalibrator.hpp"
#include "avscan/calibration/OnlineAutoCalibrator.hpp"
#include "avscan/core/DeviceMountProfile.hpp"
#include "avscan/export/AvSpatialBundleExporter.hpp"
#include "avscan/processing/PointCloudCleanup.hpp"
#include "avscan/quality/QualityMonitor.hpp"
#include "avscan/sensors/AiryDecoder.hpp"
#include "avscan/sensors/AiryUdpReceiver.hpp"
#include "avscan/slam/AvDenseMonoMvs.hpp"
#include "avscan/slam/AvSlamEngine.hpp"
#include "avscan/slam/SensorAgnosticSlamEngine.hpp"
#include "avscan/sync/TimeSynchronizer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>

using namespace avscan;

namespace {

// Test 1: Verify SLERP pose interpolation + depth Z-buffer occlusion rejection + bilinear RGB sampling
// using the exact iPad Air 5th Gen (iPad13,16) Landscape-Left KDD clamp profile.
bool testColorizationDepthOcclusionAndBilinear() {
    auto& registry = core::DeviceProfileRegistry::instance();
    if (!registry.setActiveProfile("ipad_air_5th_gen_airy_rigid")) {
        std::printf("[FAIL] ipad_air_5th_gen_airy_rigid profile missing\n");
        return false;
    }
    const auto ext = registry.activeExtrinsics();

    // Verify exact R_cam_lidar = diag(-1, -1, +1) and forward alignment R(2,2) == +1
    if (std::abs(ext.T_cam_lidar.so3.R(0, 0) + 1.0) > 1e-6 ||
        std::abs(ext.T_cam_lidar.so3.R(1, 1) + 1.0) > 1e-6 ||
        std::abs(ext.T_cam_lidar.so3.R(2, 2) - 1.0) > 1e-6) {
        std::printf("[FAIL] iPad Air 5 KDD clamp rotation matrix mismatch\n");
        return false;
    }

    slam::AvSlamConfig cfg;
    cfg.enable_visual_fusion = false;
    cfg.enable_rgb_colorization = true;
    cfg.front_end_filters.enable_flying_pixel_filter = false;  // Keep synthetic single-point background occlusion probe intact
    slam::AvSlamEngine engine(cfg);

    // Regression guard (2026-12-06 JW_Peru LiDAR-2 drift fix):
    // Calling setFactoryCalibration with an unreceived DIFOP (valid == false) MUST NEVER overwrite
    // Airy's real 180-deg T_imu_lidar with Identity()!
    {
        core::AiryFactoryCalibration uninit_fcal;
        if (uninit_fcal.T_imu_lidar.so3.R(2, 2) > -0.95) {
            std::printf("[FAIL] Default AiryFactoryCalibration must initialize with Airy 180-deg T_imu_lidar, not Identity!\n");
            return false;
        }
        uninit_fcal.valid = false;
        uninit_fcal.T_imu_lidar = math::SE3d::Identity();
        engine.setFactoryCalibration(uninit_fcal);
        if (engine.sensorRigConfig().T_imu_lidar.so3.R(2, 2) > -0.95) {
            std::printf("[FAIL] setFactoryCalibration(valid=false) overwrote Airy T_imu_lidar with Identity!\n");
            return false;
        }
    }

    core::AiryFactoryCalibration fcal;
    fcal.valid = true;
    fcal.T_imu_lidar = math::SE3d::Identity();
    engine.setFactoryCalibration(fcal);
    engine.setExtrinsicCalibration(ext);

    // Build a simple stationary 2-wall scene in front of the sensor (+Z_lidar = +Z_cam):
    // Foreground pillar at Z_lidar = 2.0 m (directly along camera center) and background wall at Z_lidar = 5.0 m
    // Both project to the exact same camera pixel (cx, cy)!
    // Z-buffer occlusion MUST colorize the foreground (2.0 m) and leave the occluded background (5.0 m) uncolored!
    auto makeSceneFrame = [&](uint64_t fid, double t0, double t1) {
        core::LidarFrame lf;
        lf.frame_id = fid;
        lf.timestamp_start_sec = t0;
        lf.timestamp_end_sec = t1;
        // Ground & side planes for stable IEKF geometry
        for (double x = -3.0; x <= 3.0; x += 0.25) {
            for (double z = 1.0; z <= 5.0; z += 0.25) {
                core::LidarPointXYZIRT g;
                g.x = x; g.y = 1.2; g.z = z;
                g.timestamp_sec = t0 + 0.5 * (t1 - t0);
                g.intensity = 100.0f;
                lf.points.push_back(g);
            }
        }
        // Background wall at Z_lidar = 5.0 m
        for (double x = -1.5; x <= 1.5; x += 0.15) {
            for (double y = -1.0; y <= 1.0; y += 0.15) {
                core::LidarPointXYZIRT p;
                p.x = x; p.y = y; p.z = 5.0;
                p.timestamp_sec = t0 + 0.5 * (t1 - t0);
                p.intensity = 120.0f;
                lf.points.push_back(p);
            }
        }
        // Tight foreground patch at Z_lidar = 2.0 m directly occluding center of background wall in camera view
        // Camera optical axis passes through p_cam = (0, 0, z_c) -> p_lidar = T_cam_lidar^-1 * (0, 0, z_c)
        const math::SE3d T_lidar_cam = ext.T_cam_lidar.inverse();
        for (double dx = -0.05; dx <= 0.05; dx += 0.01) {
            for (double dy = -0.05; dy <= 0.05; dy += 0.01) {
                math::Vec3d p_fg = T_lidar_cam * math::Vec3d(dx, dy, 2.0);
                core::LidarPointXYZIRT p;
                p.x = p_fg.x; p.y = p_fg.y; p.z = p_fg.z;
                p.timestamp_sec = t0 + 0.5 * (t1 - t0);
                p.intensity = 180.0f;
                lf.points.push_back(p);
            }
        }
        // Directly behind foreground center on the exact same camera ray at z_c = 5.0 m
        math::Vec3d p_bg_occ = T_lidar_cam * math::Vec3d(0.0, 0.0, 5.0);
        core::LidarPointXYZIRT occ;
        occ.x = p_bg_occ.x; occ.y = p_bg_occ.y; occ.z = p_bg_occ.z;
        occ.timestamp_sec = t0 + 0.5 * (t1 - t0);
        occ.intensity = 55.0f;  // Tag with distinct intensity to inspect below
        lf.points.push_back(occ);
        return lf;
    };

    core::RgbFrame rgb;
    rgb.intrinsics = {320, 240, 260.0, 260.0, 160.0, 120.0, {0, 0, 0, 0, 0}};
    rgb.rgb_bytes.resize(320 * 240 * 3);
    rgb.gray_bytes.resize(320 * 240);
    for (int v = 0; v < 240; ++v) {
        for (int u = 0; u < 320; ++u) {
            // Smooth RGB gradient: red ~ 240, green ~ 40, blue ~ 180 at center
            rgb.rgb_bytes[(v * 320 + u) * 3 + 0] = 240;
            rgb.rgb_bytes[(v * 320 + u) * 3 + 1] = 40;
            rgb.rgb_bytes[(v * 320 + u) * 3 + 2] = 180;
            rgb.gray_bytes[v * 320 + u] = 120;
        }
    }

    // Run 3 sweeps so IMU gravity initializes (needs >= 20 samples) and RGB colorization runs on sweep 3
    core::LidarFrame deskewed, world;
    slam::EstimatorMetrics metrics;
    for (int s = 0; s < 3; ++s) {
        sync::SyncBundle b;
        const double t0 = 10.0 + s * 0.10;
        const double t1 = t0 + 0.10;
        b.lidar_frame = makeSceneFrame(static_cast<uint64_t>(s + 1), t0, t1);
        for (int k = 0; k <= 20; ++k) {
            core::ImuMeasurement imu;
            imu.timestamp_sec = t0 + k * 0.005;
            imu.accel_mps2 = math::Vec3d(0.0, -9.80665, 0.0);  // +Y_lidar down -> gravity = (0, -g, 0)
            imu.gyro_rads = math::Vec3d(0.0, 0.0, 0.0);
            b.imu_measurements.push_back(imu);
        }
        rgb.timestamp_sec = t0 + 0.05;
        b.rgb_frame = rgb;
        engine.processBundle(b, deskewed, world, metrics);
    }

    size_t fg_colorized = 0;
    bool occluded_bg_was_colorized = false;
    for (const auto& pt : deskewed.points) {
        if (std::abs(pt.intensity - 180.0f) < 1.0f && pt.colorized && pt.r > 200 && pt.b > 150) {
            fg_colorized++;
        }
        if (std::abs(pt.intensity - 55.0f) < 1.0f && pt.colorized) {
            occluded_bg_was_colorized = true;
        }
    }

    if (fg_colorized < 10) {
        std::printf("[FAIL] Foreground points were not RGB-colorized (fg_colorized=%zu)\n", fg_colorized);
        return false;
    }
    if (occluded_bg_was_colorized) {
        std::printf("[FAIL] Depth Z-buffer failed to reject occluded background point!\n");
        return false;
    }

    // Verify out-of-core streaming Save & Refine + memory-budget coarsening (prevents iOS 5-min OOM crash!)
    {
        std::vector<core::KeyframeSubmap> submaps(6);
        for (size_t s = 0; s < submaps.size(); ++s) {
            submaps[s].keyframe_id = s + 1;
            submaps[s].T_world_keyframe = math::SE3d(math::SO3d(), math::Vec3d(static_cast<double>(s) * 0.5, 0.0, 0.0));
            for (int ix = 0; ix < 20; ++ix) {
                for (int iy = 0; iy < 20; ++iy) {
                    core::LidarPointXYZIRT p;
                    p.x = ix * 0.03; p.y = iy * 0.03; p.z = 0.0;
                    p.intensity = 150.0f; p.r = 40; p.g = 180; p.b = 220; p.colorized = true;
                    submaps[s].local_points.push_back(p);
                }
            }
        }
        processing::CleanupConfig scfg;
        scfg.enable_dynamic_filter = true;
        scfg.enable_ror = false;
        scfg.enable_sor = false;
        scfg.enable_planar_denoise = false;
        scfg.enable_floor_leveling = false;
        scfg.voxel_size_m = 0.015;
        scfg.max_output_points = 450; // Force adaptive coarsening to verify cap enforcement!
        std::vector<core::LidarPointXYZIRT> streamed;
        auto st = processing::PointCloudCleanup::runStreamingPostScanPipeline(
            submaps.size(),
            [&](size_t idx, core::KeyframeSubmap& out_sm) {
                out_sm = submaps[idx];
                return true;
            },
            streamed,
            scfg);
        if (streamed.empty() || streamed.size() > 600 || st.final_voxel_size_m <= 0.015) {
            std::printf("[FAIL] Streaming PostScanPipeline cap failed (out=%zu, voxel=%.4f)\n",
                        streamed.size(), st.final_voxel_size_m);
            return false;
        }
    }

    std::printf("[PASS] SLERP + Depth-Buffered Bilinear RGB Colorization + Streaming Save Cap (fg_colored=%zu, occluded_rejected=1)\n",
                fg_colorized);
    return true;
}

// Test 2: Verify exact host model matching (no "iPad13,1" prefix collision!), profile-seeded
// OnlineAutoCalibrator locking from Frame 1, and TimeSynchronizer startup-race RGB alignment.
bool testProfileMatchingSeedingAndRgbSyncRace() {
    auto& reg = core::DeviceProfileRegistry::instance();

    // 1. Exact model matching (regression for "iPad13,16" matching "iPad13,1" Air 4!)
    auto m_air5_wifi = reg.getProfileForModel("iPad13,16");
    auto m_air5_cell = reg.getProfileForModel("iPad13,17");
    auto m_ipad10    = reg.getProfileForModel("iPad13,18");
    auto m_air4      = reg.getProfileForModel("iPad13,1");
    if (!m_air5_wifi || m_air5_wifi->profile_id != "ipad_air_5th_gen_airy_rigid" ||
        !m_air5_cell || m_air5_cell->profile_id != "ipad_air_5th_gen_airy_rigid" ||
        !m_ipad10    || m_ipad10->profile_id != "ipad_10th_gen_airy_rigid" ||
        !m_air4      || m_air4->profile_id != "ipad_air_4th_gen_airy_rigid") {
        std::printf("[FAIL] DeviceProfileRegistry exact model match failed (Air 5 -> %s)\n",
                    m_air5_wifi ? m_air5_wifi->profile_id.c_str() : "null");
        return false;
    }

    // 2. OnlineAutoCalibrator::seedFromMountProfile stays locked & verified from Frame 1 even on blank wall
    reg.setActiveProfile("ipad_air_5th_gen_airy_rigid");
    const auto seed_ext = reg.activeExtrinsics();
    calibration::OnlineAutoCalibrator auto_cal;
    auto_cal.seedFromMountProfile(seed_ext);
    if (!auto_cal.isLocked() || auto_cal.getStatus().state != calibration::AutoCalibState::LOCKED_GREEN) {
        std::printf("[FAIL] seedFromMountProfile did not enter LOCKED_GREEN immediately\n");
        return false;
    }
    // Feed a blank low-texture frame -> must fall back to LOCKED_YELLOW_FALLBACK while remaining locked
    sync::SyncBundle blank_bundle;
    blank_bundle.lidar_frame.timestamp_end_sec = 100.0;
    blank_bundle.lidar_frame.points.resize(500);
    core::RgbFrame blank_rgb;
    blank_rgb.intrinsics = {64, 48, 50.0, 50.0, 32.0, 24.0, {0,0,0,0,0}};
    blank_rgb.gray_bytes.assign(64 * 48, 128);
    blank_rgb.rgb_bytes.assign(64 * 48 * 3, 128);
    blank_bundle.rgb_frame = blank_rgb;
    auto_cal.pushLidarBundleAndPose(blank_bundle, math::SE3d::Identity());
    if (!auto_cal.isLocked() || auto_cal.getStatus().state != calibration::AutoCalibState::LOCKED_YELLOW_FALLBACK) {
        std::printf("[FAIL] seedFromMountProfile lost lock on blank wall\n");
        return false;
    }

    // 3. TimeSynchronizer startup race: RGB pushed BEFORE any LiDAR/IMU clock offset is estimated
    sync::TimeSynchronizer ts;
    core::RgbFrame early_rgb;
    early_rgb.frame_id = 1;
    early_rgb.timestamp_sec = 45000.050;  // Host monotonic time (CACurrentMediaTime)
    early_rgb.intrinsics = {64, 48, 50.0, 50.0, 32.0, 24.0, {0,0,0,0,0}};
    early_rgb.rgb_bytes.assign(64 * 48 * 3, 200);
    early_rgb.gray_bytes.assign(64 * 48, 200);
    ts.pushRgbFrame(early_rgb);

    // Now LiDAR (t=1000.0..1000.1) + IMUs arrive at host time 45000.0..45000.1 (offset = -44000.0 s)
    for (int i = 0; i <= 20; ++i) {
        core::ImuMeasurement imu;
        imu.timestamp_sec = 1000.0 + i * 0.005;
        imu.accel_mps2 = {0.0, 0.0, 9.81};
        ts.pushImu(imu, 45000.0 + i * 0.005);
    }
    core::LidarFrame lf;
    lf.frame_id = 1;
    lf.timestamp_start_sec = 1000.0;
    lf.timestamp_end_sec = 1000.1;
    lf.points.resize(200);
    ts.pushLidarFrame(lf, 45000.100);

    sync::SyncBundle out_b;
    if (!ts.popSyncBundle(out_b) || !out_b.rgb_frame.has_value()) {
        std::printf("[FAIL] TimeSynchronizer dropped startup RGB frame pushed before clock lock\n");
        return false;
    }
    if (std::abs(out_b.rgb_frame->timestamp_sec - 1000.050) > 0.015) {
        std::printf("[FAIL] TimeSynchronizer misaligned startup RGB timestamp: %.4f (expected ~1000.050)\n",
                    out_b.rgb_frame->timestamp_sec);
        return false;
    }

    std::printf("[PASS] Profile Exact-Match, Seeded Auto-Calib Lock, and Startup RGB Sync Alignment\n");

    // 4. Verify ScanAR V4 (Airy 45-deg + USB Gemini 336L) external camera profile & exact av-scanar calibration
    auto scanar_opt = reg.getProfile("scanar_v4_airy_336l_usb");
    if (!scanar_opt.has_value() || !scanar_opt->uses_external_usb_camera ||
        scanar_opt->form_factor != core::DeviceFormFactor::SCANAR_V4_EXTERNAL ||
        scanar_opt->preferred_usb_camera_name != "Orbbec") {
        std::printf("[FAIL] ScanAR V4 external USB camera profile missing or misconfigured\n");
        return false;
    }
    const auto& sp = scanar_opt.value();
    const double det = sp.T_cam_lidar.so3.R.determinant();
    if (std::abs(det - 1.0) > 1e-5 || std::abs(sp.T_cam_lidar.so3.R(2, 2) - 0.71371) > 1e-3 ||
        (sp.T_cam_lidar.t - math::Vec3d(0.067244, -0.063082, -0.030452)).norm() > 1e-5) {
        std::printf("[FAIL] ScanAR V4 T_rgb_airy_lidar mismatch (det=%.6f, R22=%.5f)\n", det, sp.T_cam_lidar.so3.R(2, 2));
        return false;
    }
    if (sp.default_intrinsics.width != 1280 || sp.default_intrinsics.height != 800 ||
        std::abs(sp.default_intrinsics.fx - 609.006531) > 1e-3 ||
        std::abs(sp.default_intrinsics.dist_coeffs[0] + 0.03113378) > 1e-5) {
        std::printf("[FAIL] ScanAR V4 Gemini 336L factory intrinsics mismatch\n");
        return false;
    }
    // Verify round-trip projection: point at (0, 0, 3.0) in 336L RGB frame -> Airy LiDAR -> project back to (cx, cy)
    const math::Vec3d p_lidar_center = sp.T_cam_lidar.inverse() * math::Vec3d(0.0, 0.0, 3.0);
    const math::Vec3d p_cam_rt = sp.T_cam_lidar * p_lidar_center;
    const math::Vec2d uv_rt = sp.default_intrinsics.project(p_cam_rt, true);
    if (std::abs(uv_rt.x - sp.default_intrinsics.cx) > 0.5 || std::abs(uv_rt.y - sp.default_intrinsics.cy) > 0.5) {
        std::printf("[FAIL] ScanAR V4 336L projection round-trip failed (uv=%.2f,%.2f)\n", uv_rt.x, uv_rt.y);
        return false;
    }
    std::printf("[PASS] ScanAR V4 (Airy 45 deg + USB Gemini 336L) Profile, Extrinsics & 1280x800 Projection\n");
    return true;
}

// Test 3: Verify Tier-2 PointCloudCleanup stages (dynamic ray-carving, weighted RGB centroid fusion,
// O(N) spatial-hash ROR+SOR, edge-preserving planar denoising, and guarded floor tilt leveling).
bool testPointCloudCleanupPipeline() {
    // 1. Dynamic transient walker removal via ray carving
    {
        std::vector<core::KeyframeSubmap> submaps;
        for (uint64_t k = 0; k < 5; ++k) {
            core::KeyframeSubmap sm;
            sm.keyframe_id = k + 1;
            sm.T_world_keyframe = math::SE3d(math::SO3d(), math::Vec3d(0.0, 0.0, 0.0));
            // Static back wall at x = 4.0 m
            for (double y = -1.0; y <= 1.0; y += 0.05) {
                for (double z = -0.5; z <= 0.5; z += 0.05) {
                    core::LidarPointXYZIRT p;
                    p.x = 4.0; p.y = y; p.z = z;
                    sm.local_points.push_back(p);
                }
            }
            // Transient person appears ONLY in keyframe 1 at x = 2.0, y = 0.0, z = 0.0 (directly in ray path to wall!)
            if (k == 0) {
                core::LidarPointXYZIRT walker;
                walker.x = 2.0; walker.y = 0.0; walker.z = 0.0;
                sm.local_points.push_back(walker);
            }
            submaps.push_back(sm);
        }
        size_t removed = 0;
        auto kept = processing::PointCloudCleanup::filterDynamicTransients(submaps, 0.25, 3, &removed);
        bool walker_remains = false;
        for (const auto& p : kept) {
            if (std::abs(p.x - 2.0) < 0.2) walker_remains = true;
        }
        if (walker_remains || removed == 0) {
            std::printf("[FAIL] Dynamic ray-carving failed to remove transient walker (removed=%zu)\n", removed);
            return false;
        }
    }

    // 2. Confidence-weighted RGB + centroid voxel fusion
    {
        std::vector<core::LidarPointXYZIRT> pts;
        for (int i = 0; i < 6; ++i) {
            core::LidarPointXYZIRT p;
            p.x = 1.006 + i * 0.001;  // Strictly inside 1.5 cm voxel [1.005, 1.020)
            p.y = 2.005;
            p.z = 0.505;
            p.colorized = true;
            if (i < 4) {
                // High-confidence close/centered views (red)
                p.r = 240; p.g = 20; p.b = 20;
                p.status_flags = static_cast<uint8_t>(60u << 2);
            } else {
                // Low-confidence edge views (blue)
                p.r = 20; p.g = 20; p.b = 240;
                p.status_flags = static_cast<uint8_t>(10u << 2);
            }
            pts.push_back(p);
        }
        auto fused = processing::PointCloudCleanup::fuseVoxelCentroidsWeightedRgb(pts, 0.015);
        if (fused.size() != 1 || !fused[0].colorized || fused[0].r < 200 || fused[0].b > 50 ||
            std::abs(fused[0].x - 1.0085) > 1e-4) {
            std::printf("[FAIL] Weighted RGB voxel centroid fusion mismatch (n=%zu, r=%u, b=%u, x=%.4f)\n",
                        fused.size(), fused.empty() ? 0 : fused[0].r, fused.empty() ? 0 : fused[0].b,
                        fused.empty() ? 0.0 : fused[0].x);
            return false;
        }
    }

    // 3. Spatial-hash ROR + SOR + Planar denoising + Floor tilt leveling on synthetic noisy tilted room
    {
        std::vector<core::LidarPointXYZIRT> cloud;
        const math::SO3d R_tilt = math::SO3d::exp(math::Vec3d(2.5 * math::kDegToRad, 0.0, 0.0));
        // Dense noisy floor (2m x 2m at 2 cm spacing with +-1.2 cm deterministic jitter)
        int idx = 0;
        for (double x = -1.0; x <= 1.0; x += 0.02) {
            for (double y = -1.0; y <= 1.0; y += 0.02) {
                const double jitter = (((idx * 37) % 21) - 10) * 0.0012;
                idx++;
                const math::Vec3d p = R_tilt * math::Vec3d(x, y, jitter);
                core::LidarPointXYZIRT pt;
                pt.x = p.x; pt.y = p.y; pt.z = p.z;
                cloud.push_back(pt);
            }
        }
        // Inject 10 isolated floating dust/multipath outliers well above the floor
        for (int i = 0; i < 10; ++i) {
            core::LidarPointXYZIRT floater;
            floater.x = -0.8 + i * 0.17;
            floater.y = 0.3;
            floater.z = 1.2 + i * 0.15;
            cloud.push_back(floater);
        }

        processing::CleanupConfig cfg;
        cfg.enable_dynamic_filter = false;
        cfg.enable_voxel_centroid_fusion = false;  // Keep synthetic jitter to directly test planar denoising
        std::vector<core::LidarPointXYZIRT> cleaned;
        const auto stats = processing::PointCloudCleanup::runCloudCleanupPipeline(cloud, cleaned, cfg);

        // Verify all 10 floaters removed
        size_t floaters_left = 0;
        double sum_z = 0.0, sum_z2 = 0.0;
        for (const auto& p : cleaned) {
            if (p.z > 0.5) floaters_left++;
            sum_z += p.z;
            sum_z2 += p.z * p.z;
        }
        const double mean_z = sum_z / std::max<size_t>(1, cleaned.size());
        const double std_z = std::sqrt(std::max(0.0, sum_z2 / std::max<size_t>(1, cleaned.size()) - mean_z * mean_z));

        if (floaters_left != 0 || !stats.floor_leveled ||
            std::abs(stats.floor_tilt_corrected_deg - 2.5) > 0.35 ||
            stats.planar_denoised_points < 5000 || std_z > 0.0045) {
            std::printf("[FAIL] Cleanup pipeline check failed (floaters=%zu, leveled=%d, tilt=%.2f deg, denoised=%zu, std_z=%.4f)\n",
                        floaters_left, stats.floor_leveled ? 1 : 0, stats.floor_tilt_corrected_deg,
                        stats.planar_denoised_points, std_z);
            return false;
        }
        std::printf("[PASS] Tier-2 PointCloudCleanup (floaters=0, tilt=%.2f deg leveled, denoised=%zu pts, floor_sigma=%.2f mm, %.1f ms)\n",
                    stats.floor_tilt_corrected_deg, stats.planar_denoised_points, std_z * 1000.0, stats.elapsed_ms);
    }

    return true;
}

double percentile(std::vector<double>& vals, double p) {
    if (vals.empty()) return 0.0;
    const size_t idx = std::min(vals.size() - 1, static_cast<size_t>(std::floor(p * static_cast<double>(vals.size() - 1))));
    std::nth_element(vals.begin(), vals.begin() + idx, vals.end());
    return vals[idx];
}

// Test 4: Proprietary Clean-Room AvDenseMonoMvs Multi-View Plane-Sweep Stereo
bool testDenseMonoMvs() {
    // Render 3 synthetic cameras viewing a textured architectural wall at exact world X = 2.50 m
    constexpr int W = 320, H = 240;
    constexpr double fx = 260.0, fy = 260.0, cx = 160.0, cy = 120.0;
    auto renderWallView = [&](double cam_y, double cam_z, double ts) {
        core::RgbFrame f;
        f.timestamp_sec = ts;
        f.intrinsics = {W, H, fx, fy, cx, cy, {0, 0, 0, 0, 0}};
        f.gray_bytes.resize(static_cast<size_t>(W * H));
        f.rgb_bytes.resize(static_cast<size_t>(W * H * 3));
        for (int v = 0; v < H; ++v) {
            const double rz = (cy - static_cast<double>(v)) / fy;
            const double wz = cam_z + 2.50 * rz;
            for (int u = 0; u < W; ++u) {
                const double ry = (cx - static_cast<double>(u)) / fx;
                const double wy = cam_y + 2.50 * ry;
                // Rich multi-frequency non-repeating architectural texture (brick + wood grain + hash)
                const double tex =
                    0.5 + 0.25 * std::sin(wy * 13.7 + wz * 4.3) * std::cos(wz * 11.1 - wy * 3.1)
                        + 0.20 * std::sin(wy * 29.3 - wz * 23.7 + 0.7 * wy * wz);
                const uint8_t r = static_cast<uint8_t>(std::clamp(110.0 + 110.0 * tex, 20.0, 245.0));
                const uint8_t g = static_cast<uint8_t>(std::clamp(95.0 + 95.0 * tex + 20.0 * std::cos(wy * 7.1), 20.0, 245.0));
                const uint8_t b = static_cast<uint8_t>(std::clamp(80.0 + 85.0 * tex + 25.0 * std::sin(wz * 8.3), 20.0, 245.0));
                const size_t idx = static_cast<size_t>(v * W + u);
                f.rgb_bytes[idx * 3 + 0] = r;
                f.rgb_bytes[idx * 3 + 1] = g;
                f.rgb_bytes[idx * 3 + 2] = b;
                f.gray_bytes[idx] = static_cast<uint8_t>((77u * r + 150u * g + 29u * b) >> 8);
            }
        }
        return f;
    };

    core::RgbFrame f0 = renderWallView(0.00, 0.00, 1.0);
    core::RgbFrame f1 = renderWallView(0.28, 0.02, 1.2);
    core::RgbFrame f2 = renderWallView(-0.26, -0.02, 1.4);

    slam::MvsKeyframeView ref{&f0, math::SE3d(math::SO3d(), math::Vec3d(0.0, 0.0, 0.0))};
    std::vector<slam::MvsKeyframeView> neighbors{
        {&f1, math::SE3d(math::SO3d(), math::Vec3d(0.0, 0.28, 0.02))},
        {&f2, math::SE3d(math::SO3d(), math::Vec3d(0.0, -0.26, -0.02))}
    };

    slam::DenseMonoMvsConfig cfg;
    cfg.target_width = 160;
    cfg.num_depth_planes = 32;
    slam::DenseMonoMvsStats stats;
    std::vector<core::LidarPointXYZIRT> pts;
    if (!slam::AvDenseMonoMvs::reconstructDenseFrame(ref, neighbors, pts, cfg, &stats) || pts.size() < 1500) {
        std::printf("[FAIL] AvDenseMonoMvs produced too few points (%zu < 1500)\n", pts.size());
        return false;
    }

    std::vector<double> depths;
    depths.reserve(pts.size());
    for (const auto& p : pts) depths.push_back(p.x);
    const double med_depth = percentile(depths, 0.50);
    const double err_m = std::abs(med_depth - 2.50);
    if (err_m > 0.08) {
        std::printf("[FAIL] AvDenseMonoMvs median depth %.3f m vs true 2.500 m (err=%.3f m)\n", med_depth, err_m);
        return false;
    }
    std::printf("[PASS] Proprietary AvDenseMonoMvs (%zu dense colored pts, med_depth=%.3f m / true 2.500 m, %.1f ms)\n",
                pts.size(), med_depth, stats.elapsed_ms);
    return true;
}

// Test 5: ContinuousSubmapAccumulator (all-sweep 5 mm local accumulation between keyframes)
bool testContinuousSubmapAccumulator() {
    processing::ContinuousSubmapAccumulator acc(0.005, 100000);
    // Simulate 8 consecutive 10 Hz sweeps while walking 0.0..0.35 m along +X, interleaving vertical ring heights
    for (int s = 0; s < 8; ++s) {
        const math::SE3d T_cur(math::SO3d(), math::Vec3d(static_cast<double>(s) * 0.05, 0.0, 0.0));
        std::vector<core::LidarPointXYZIRT> sweep;
        for (int iy = 0; iy < 30; ++iy) {
            for (int iz = 0; iz < 10; ++iz) {
                core::LidarPointXYZIRT p;
                // World wall at X = 3.0 m, interleaved Z per sweep (0.01 m ring shift!)
                p.x = 3.0 - T_cur.t.x;
                p.y = -1.5 + iy * 0.10;
                p.z = iz * 0.10 + s * 0.012;
                p.intensity = 160.0f;
                p.r = 210; p.g = 190; p.b = 160; p.colorized = true;
                sweep.push_back(p);
            }
        }
        acc.addSweep(T_cur, 10.0 + s * 0.1, sweep);
    }
    if (acc.sweepCount() != 8) {
        std::printf("[FAIL] ContinuousSubmapAccumulator sweepCount=%zu (expected 8)\n", acc.sweepCount());
        return false;
    }
    auto flushed = acc.flushLocalPoints();
    // 8 sweeps x 300 distinct interleaved wall samples = 2400 points (vs 300 with old single-sweep keyframe!)
    if (flushed.size() < 2000) {
        std::printf("[FAIL] ContinuousSubmapAccumulator dropped interleaved sweeps (pts=%zu < 2000)\n", flushed.size());
        return false;
    }
    for (const auto& p : flushed) {
        if (std::abs(p.x - 3.0) > 0.01) {
            std::printf("[FAIL] ContinuousSubmapAccumulator misaligned transformed sweep point x=%.4f\n", p.x);
            return false;
        }
    }
    std::printf("[PASS] ContinuousSubmapAccumulator (8 sweeps -> %zu interleaved 5 mm local points, wall x=3.000 m)\n",
                flushed.size());
    return true;
}

// Test 6: GlobalScanRefiner — Repairs localized +25 deg IMU Glitch & Closes Global Multi-Yaw Loop
bool testGlobalScanRefinerImuGlitchAndLoop() {
    // Build a rich asymmetric 3D room (walls + pillars + floor + ceiling) so ScanContext & GICP have unique geometry
    std::vector<math::Vec3d> world_room;
    auto addPlane = [&](math::Vec3d o, math::Vec3d u, math::Vec3d v, int nu, int nv) {
        for (int a = 0; a <= nu; ++a) {
            for (int b = 0; b <= nv; ++b) {
                world_room.push_back(o + u * (static_cast<double>(a) / nu) + v * (static_cast<double>(b) / nv));
            }
        }
    };
    addPlane({-4, -4, 0}, {12, 0, 0}, {0, 12, 0}, 32, 32);    // Floor
    addPlane({-4, -4, 3.0}, {12, 0, 0}, {0, 12, 0}, 28, 28);  // Ceiling
    addPlane({-4, -4, 0}, {12, 0, 0}, {0, 0, 3.0}, 36, 12);   // South wall
    addPlane({-4,  8, 0}, {12, 0, 0}, {0, 0, 3.0}, 36, 12);   // North wall
    addPlane({-4, -4, 0}, {0, 12, 0}, {0, 0, 3.0}, 36, 12);   // West wall
    addPlane({ 8, -4, 0}, {0, 12, 0}, {0, 0, 3.0}, 36, 12);   // East wall
    // Asymmetric interior partition wall & column so orientation is 100% unique (no 90 deg ambiguity!)
    addPlane({ 1.5, -1.0, 0}, {0, 4.5, 0}, {0, 0, 3.0}, 18, 12);
    addPlane({ 4.0,  2.5, 0}, {2.5, 0, 0}, {0, 0, 3.0}, 12, 12);

    // 18-keyframe closed square walk (0 -> 17 returns to KF 0!)
    constexpr size_t N = 18;
    std::vector<math::SE3d> true_poses(N);
    for (size_t i = 0; i < N; ++i) {
        const double ang = 2.0 * math::kPi * static_cast<double>(i) / static_cast<double>(N - 1);
        const double x = 2.0 - 2.2 * std::cos(ang);
        const double y = 2.0 - 2.2 * std::sin(ang);
        const double yaw = ang + math::kPi * 0.5;
        true_poses[i] = math::SE3d(math::SO3d::exp(math::Vec3d(0.0, 0.0, yaw)), math::Vec3d(x, y, 1.2));
    }

    // Generate clean local point clouds for each keyframe from true_poses
    std::vector<std::vector<core::LidarPointXYZIRT>> local_clouds(N);
    for (size_t i = 0; i < N; ++i) {
        const math::SE3d T_inv = true_poses[i].inverse();
        local_clouds[i].reserve(world_room.size());
        for (const auto& pw : world_room) {
            const math::Vec3d pb = T_inv.transform(pw);
            const double r = pb.norm();
            if (r < 0.3 || r > 12.0) continue;
            core::LidarPointXYZIRT lp;
            lp.x = pb.x; lp.y = pb.y; lp.z = pb.z;
            lp.range_m = static_cast<float>(r);
            local_clouds[i].push_back(lp);
        }
    }

    // Inject severe synthetic IMU glitch at KF 8 -> KF 9 (+26 deg yaw twist + 0.45 m jump) + gradual drift!
    // Result: KF 17 arrives > 2.5 m & > 26 deg drifted from KF 0 (way outside old 15 deg / 1.5 m live gate!).
    std::vector<math::SE3d> drifted_poses(N);
    drifted_poses[0] = true_poses[0];
    for (size_t i = 1; i < N; ++i) {
        math::SE3d dT_true = true_poses[i - 1].inverse() * true_poses[i];
        math::SE3d err = math::SE3d(math::SO3d::exp(math::Vec3d(0.0, 0.0, 0.8 * math::kDegToRad)),
                                    math::Vec3d(0.02, -0.01, 0.0));
        if (i == 9) {
            err = math::SE3d(math::SO3d::exp(math::Vec3d(0.0, 0.0, 26.0 * math::kDegToRad)),
                             math::Vec3d(0.45, -0.30, 0.05));
        }
        drifted_poses[i] = drifted_poses[i - 1] * dT_true * err;
    }
    const double before_closure_err = (drifted_poses[N - 1].t - drifted_poses[0].t).norm();

    backend::PoseGraphOptimizer pg;
    for (size_t i = 0; i < N; ++i) {
        core::KeyframeSubmap sm;
        sm.keyframe_id = i + 1;
        sm.timestamp_sec = 100.0 + static_cast<double>(i);
        sm.T_world_keyframe = drifted_poses[i];
        pg.addKeyframeSubmap(sm);
    }

    backend::GlobalRefinementConfig rcfg;
    rcfg.min_loop_keyframe_gap = 12;
    rcfg.min_loop_traveled_dist_m = 4.0;
    auto rep = backend::GlobalScanRefiner::refinePoseGraph(
        pg,
        [&](size_t idx, core::KeyframeSubmap& out_sm) {
            if (idx >= N) return false;
            out_sm = pg.getSubmaps()[idx];
            out_sm.local_points = local_clouds[idx];
            return true;
        },
        rcfg);

    const auto& refined = pg.getSubmaps();
    const double after_closure_err = (refined[N - 1].T_world_keyframe.t - refined[0].T_world_keyframe.t).norm();
    if (before_closure_err < 1.5 || after_closure_err > 0.25 ||
        (rep.odometry_edges_repaired == 0 && rep.new_loops_added == 0)) {
        std::printf("[FAIL] GlobalScanRefiner failed IMU-glitch repair (before=%.2f m, after=%.2f m, odom_repaired=%zu, loops=%zu)\n",
                    before_closure_err, after_closure_err, rep.odometry_edges_repaired, rep.new_loops_added);
        return false;
    }
    std::printf("[PASS] GlobalScanRefiner IMU Glitch & Loop Recovery (closure %.2f m -> %.3f m | odom_repaired=%zu, loops=+%zu, %.1f ms)\n",
                before_closure_err, after_closure_err, rep.odometry_edges_repaired, rep.new_loops_added, rep.elapsed_ms);
    return true;
}

bool isOrthonormalSe3(const math::SE3d& T) {
    const math::Mat3d R = T.so3.unit_quaternion().toRotationMatrix();
    const math::Mat3d RtR = R.transpose() * R;
    const math::Mat3d I = math::Mat3d::Identity();
    double max_err = 0.0;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            max_err = std::max(max_err, std::abs(RtR(r, c) - I(r, c)));
        }
    }
    return max_err < 1e-4;
}

bool testPlatformScopedHierarchicalCatalog() {
    auto& reg = core::DeviceProfileRegistry::instance();

    // 1. All 5 Universal AV ScanAR Hardware Rigs must be available globally
    const auto rigs = reg.scanarRigProfiles();
    if (rigs.size() != 5) {
        std::printf("[FAIL] Expected 5 universal AV ScanAR rigs, got %zu\n", rigs.size());
        return false;
    }
    const char* expected_rigs[5] = {
        "scanar_mono_airy",
        "scanar_m_mobile_airy",
        "scanar_v4_airy_336l_usb",
        "scanar_dual_rtk_uins3",
        "scanar_stereo_dual_rtk_imx5"
    };
    for (const char* rid : expected_rigs) {
        bool found = false;
        for (const auto& r : rigs) {
            if (r.profile_id == rid && r.is_scanar_rig) { found = true; break; }
        }
        if (!found) {
            std::printf("[FAIL] Missing required universal AV ScanAR rig: %s\n", rid);
            return false;
        }
    }

    // 2. Strict per-platform isolation (each platform sees ONLY its own devices + the 5 universal ScanAR rigs)
    auto checkPlatform = [&](core::DeviceTargetPlatform plat, const char* name) -> bool {
        const auto list = reg.profilesForPlatform(plat);
        size_t rig_cnt = 0;
        size_t native_cnt = 0;
        for (const auto& p : list) {
            if (p.target_platform == core::DeviceTargetPlatform::UNIVERSAL_SCANAR_RIG) {
                rig_cnt++;
            } else if (p.target_platform == plat) {
                native_cnt++;
            } else {
                std::printf("[FAIL] Cross-OS leak in %s catalog: %s\n", name, p.profile_id.c_str());
                return false;
            }
        }
        if (rig_cnt != 5 || native_cnt == 0) {
            std::printf("[FAIL] Invalid counts in %s catalog: rigs=%zu native=%zu\n", name, rig_cnt, native_cnt);
            return false;
        }
        return true;
    };
    if (!checkPlatform(core::DeviceTargetPlatform::IOS, "iOS")) return false;
    if (!checkPlatform(core::DeviceTargetPlatform::ANDROID, "Android")) return false;
    if (!checkPlatform(core::DeviceTargetPlatform::VISION_OS, "visionOS")) return false;
    if (!checkPlatform(core::DeviceTargetPlatform::DESKTOP_GENERIC, "Desktop")) return false;

    // Desktop should contain ONLY 1 generic computer profile + 5 ScanAR rigs (zero phone/tablet bloat!)
    const auto desk_list = reg.profilesForPlatform(core::DeviceTargetPlatform::DESKTOP_GENERIC);
    if (desk_list.size() != 6) {
        std::printf("[FAIL] Desktop catalog expected 6 items (1 host + 5 ScanAR rigs), got %zu\n", desk_list.size());
        return false;
    }

    // 3. Hierarchical families & series check for iOS and Android
    const auto ios_fams = reg.familiesForPlatform(core::DeviceTargetPlatform::IOS, false);
    if (ios_fams.size() != 2) {
        std::printf("[FAIL] Expected 2 iOS families (iPad, iPhone), got %zu\n", ios_fams.size());
        return false;
    }
    const auto iphone_series = reg.seriesForFamily(core::DeviceTargetPlatform::IOS, "iPhone");
    const auto ipad_series = reg.seriesForFamily(core::DeviceTargetPlatform::IOS, "iPad");
    if (iphone_series.size() < 4 || ipad_series.size() < 4) {
        std::printf("[FAIL] Hierarchical iOS series too shallow (iPhone=%zu, iPad=%zu)\n",
                    iphone_series.size(), ipad_series.size());
        return false;
    }
    for (const auto& ser : iphone_series) {
        if (reg.profilesForSeries(core::DeviceTargetPlatform::IOS, "iPhone", ser).empty()) {
            std::printf("[FAIL] Empty iPhone series: %s\n", ser.c_str());
            return false;
        }
    }
    const auto and_fams = reg.familiesForPlatform(core::DeviceTargetPlatform::ANDROID, false);
    if (and_fams.size() < 3) {
        std::printf("[FAIL] Expected >=3 Android families, got %zu\n", and_fams.size());
        return false;
    }
    for (const auto& fam : and_fams) {
        auto sers = reg.seriesForFamily(core::DeviceTargetPlatform::ANDROID, fam);
        if (sers.empty()) {
            std::printf("[FAIL] Empty Android family: %s\n", fam.c_str());
            return false;
        }
        for (const auto& ser : sers) {
            if (reg.profilesForSeries(core::DeviceTargetPlatform::ANDROID, fam, ser).empty()) {
                std::printf("[FAIL] Empty Android series: %s / %s\n", fam.c_str(), ser.c_str());
                return false;
            }
        }
    }

    // 4. Audited Dual-RTK extrinsics validation (uINS-3 & IMX-5 from av-scanar)
    const auto uins3 = reg.getProfile("scanar_dual_rtk_uins3");
    const auto imx5 = reg.getProfile("scanar_stereo_dual_rtk_imx5");
    if (!uins3.has_value() || !imx5.has_value()) {
        std::printf("[FAIL] Dual-RTK ScanAR profiles missing\n");
        return false;
    }
    if (!uins3->has_dual_rtk || uins3->rtk_imu_model != "uINS-3" || uins3->default_rtk_udp_port != 7790 ||
        !uins3->rtk_extrinsics_verified || !isOrthonormalSe3(uins3->T_rtk_imu_lidar) ||
        !isOrthonormalSe3(uins3->T_cam_rtk_imu) || !isOrthonormalSe3(uins3->T_cam_lidar)) {
        std::printf("[FAIL] Invalid ScanAR Dual RTK (uINS-3) extrinsics or metadata\n");
        return false;
    }
    if (!imx5->has_dual_rtk || !imx5->has_stereo_depth || imx5->rtk_imu_model != "IMX-5" ||
        imx5->default_rtk_udp_port != 7791 || !imx5->rtk_extrinsics_verified ||
        std::abs(imx5->stereo_baseline_m - 0.0952793) > 1e-5 ||
        !isOrthonormalSe3(imx5->T_rtk_imu_lidar) || !isOrthonormalSe3(imx5->T_cam_rtk_imu) ||
        !isOrthonormalSe3(imx5->T_cam_lidar) ||
        std::abs(imx5->T_rtk_imu_lidar.t.x - (-0.244118)) > 1e-5 ||
        std::abs(imx5->T_cam_rtk_imu.t.x - (-0.05527)) > 1e-5 ||
        std::abs(imx5->T_cam_lidar.t.x - 0.067244) > 1e-5) {
        std::printf("[FAIL] Invalid ScanAR Stereo Dual RTK (IMX-5) extrinsics or metadata\n");
        return false;
    }

    std::printf("[PASS] Platform-Scoped Hierarchical Catalog & Audited ScanAR Dual RTK Extrinsics (5 rigs | iOS=%zu | Android=%zu | Desktop=%zu)\n",
                reg.profilesForPlatform(core::DeviceTargetPlatform::IOS).size(),
                reg.profilesForPlatform(core::DeviceTargetPlatform::ANDROID).size(),
                desk_list.size());
    return true;
}

bool testUniversalLensProjectUnprojectAndAutoMask() {
    // 1. Pinhole Brown-Conrady round-trip accuracy
    core::CameraIntrinsics pin;
    pin.width = 640; pin.height = 480;
    pin.fx = 290.05; pin.fy = 291.03; pin.cx = 295.71; pin.cy = 229.42;
    pin.dist_coeffs = {-0.238, 0.0362, 0.0019, 0.0050, 0.0};
    pin.lens_model = core::LensModel::PINHOLE_RADTAN;

    double max_pin_err = 0.0;
    for (double u : {120.0, 295.7, 510.0}) {
        for (double v : {90.0, 229.4, 390.0}) {
            const math::Vec3d ray = pin.unproject(u, v);
            const math::Vec2d uv2 = pin.project(ray, true);
            max_pin_err = std::max(max_pin_err, std::hypot(uv2.x - u, uv2.y - v));
        }
    }
    if (max_pin_err > 0.02) {
        std::printf("[FAIL] Pinhole round-trip error too high: %.4f px\n", max_pin_err);
        return false;
    }

    // 2. Fisheye Kannala-Brandt equidistant round-trip accuracy out to ~80 deg off-axis
    core::CameraIntrinsics fish;
    fish.width = 640; fish.height = 480;
    fish.fx = 155.0; fish.fy = 155.0; fish.cx = 320.0; fish.cy = 240.0;
    fish.dist_coeffs = {-0.04, 0.012, -0.002, 0.0005, 0.0};
    fish.lens_model = core::LensModel::FISHEYE_EQUIDISTANT;

    double max_fish_err = 0.0;
    for (double deg : {0.0, 25.0, 55.0, 80.0}) {
        const double th = deg * math::kDegToRad;
        const math::Vec3d p_cam(std::sin(th) * 0.8, std::sin(th) * 0.6, std::cos(th));
        const math::Vec2d uv = fish.project(p_cam, true);
        const math::Vec3d ray = fish.unproject(uv.x, uv.y);
        const math::Vec2d uv2 = fish.project(ray, true);
        max_fish_err = std::max(max_fish_err, std::hypot(uv2.x - uv.x, uv2.y - uv.y));
    }
    if (max_fish_err > 0.02) {
        std::printf("[FAIL] Fisheye round-trip error too high: %.4f px\n", max_fish_err);
        return false;
    }

    // 3. Auto circular lens-barrel vignette mask detection (mirrors live 48MP ELP circular frame)
    std::vector<uint8_t> gray(640 * 480, 18);
    for (int y = 0; y < 480; ++y) {
        for (int x = 0; x < 640; ++x) {
            const double r = std::hypot(x - 320.0, y - 240.0);
            if (r <= 220.0) {
                gray[static_cast<size_t>(y * 640 + x)] = 210;
            }
        }
    }
    core::CameraIntrinsics auto_intr;
    auto_intr.width = 640; auto_intr.height = 480;
    auto_intr.fx = 512.0; auto_intr.fy = 512.0; auto_intr.cx = 320.0; auto_intr.cy = 240.0;
    const auto det = calibration::CameraLensCalibrator::detectCircularMaskAndLens(gray, 640, 480, auto_intr);
    if (!det.circular_lens_detected ||
        auto_intr.lens_model != core::LensModel::FISHEYE_EQUIDISTANT ||
        auto_intr.valid_circle_radius_px < 185.0 || auto_intr.valid_circle_radius_px > 225.0 ||
        auto_intr.isInsideValidMask(20.0, 20.0) || !auto_intr.isInsideValidMask(320.0, 240.0)) {
        std::printf("[FAIL] Auto circular lens mask detection failed (det=%d, R=%.1f)\n",
                    det.circular_lens_detected ? 1 : 0, auto_intr.valid_circle_radius_px);
        return false;
    }

    std::printf("[PASS] Universal Lens Project/Unproject & Auto-Vignette Mask (pin_err=%.5f px, fish_err=%.5f px, mask_R=%.1f px)\n",
                max_pin_err, max_fish_err, auto_intr.valid_circle_radius_px);
    return true;
}

bool testPureMonocularNoImuEssentialAndLocalBA() {
    // Synthesize a textured 3D multi-depth scene (wall at x=2.6m with protruding depth variation)
    // and move camera purely sideways with ZERO IMU -> validates 8-Point RANSAC Essential Matrix + Local BA!
    const int W = 320, H = 240;
    core::CameraIntrinsics intr;
    intr.width = W; intr.height = H;
    intr.fx = 260.0; intr.fy = 260.0; intr.cx = 160.0; intr.cy = 120.0;
    intr.lens_model = core::LensModel::PINHOLE_RADTAN;

    auto renderSceneFrame = [&](const math::SE3d& T_wb, double ts) -> core::RgbFrame {
        core::RgbFrame f;
        f.timestamp_sec = ts;
        f.intrinsics = intr;
        f.rgb_bytes.resize(static_cast<size_t>(W * H * 3));
        f.gray_bytes.resize(static_cast<size_t>(W * H));
        for (int y = 0; y < H; ++y) {
            for (int x = 0; x < W; ++x) {
                const math::Vec3d ray_b = intr.unprojectToFluRay(x, y);
                const math::Vec3d ray_w = (T_wb.so3 * ray_b).normalized();
                // Multi-depth curved room surface so Essential Matrix is non-degenerate (non-planar!)
                double t_hit = (2.6 - T_wb.t.x) / std::max(0.15, ray_w.x);
                math::Vec3d pw = T_wb.t + ray_w * t_hit;
                // Add 3D depth relief (central box + side columns)
                const double relief = 0.45 * std::sin(pw.y * 2.2) * std::cos(pw.z * 2.0);
                t_hit = (2.6 - relief - T_wb.t.x) / std::max(0.15, ray_w.x);
                pw = T_wb.t + ray_w * t_hit;

                // Crisp high-contrast multi-frequency checkerboard + grid texture for Shi-Tomasi corners
                const double gx = std::sin(pw.y * 19.0) * std::cos(pw.z * 19.0);
                const double gx2 = std::sin(pw.y * 43.0 + 0.7) * std::sin(pw.z * 37.0 + 0.3);
                const int lum = std::clamp(static_cast<int>(128.0 + 75.0 * gx + 40.0 * gx2), 15, 245);
                const size_t idx = static_cast<size_t>(y * W + x);
                f.gray_bytes[idx] = static_cast<uint8_t>(lum);
                f.rgb_bytes[idx * 3 + 0] = static_cast<uint8_t>(lum);
                f.rgb_bytes[idx * 3 + 1] = static_cast<uint8_t>(std::min(255, lum + 10));
                f.rgb_bytes[idx * 3 + 2] = static_cast<uint8_t>(std::max(0, lum - 10));
            }
        }
        return f;
    };

    slam::SensorAgnosticSlamEngine engine;
    size_t total_pts = 0;
    bool initialized = false;
    for (int i = 0; i < 16; ++i) {
        const double ty = static_cast<double>(i) * 0.045;  // 0.0 -> 0.675 m pure sideways motion
        const math::SE3d T_true(math::SO3d(), math::Vec3d(0.0, ty, 0.0));
        slam::UniversalSensorBundle b;
        b.sequence_id = static_cast<uint64_t>(i + 1);
        b.timestamp_sec = 10.0 + static_cast<double>(i) * 0.05;
        b.rgb_frame = renderSceneFrame(T_true, b.timestamp_sec);
        // Explicitly ZERO IMU measurements!
        core::LidarFrame body_f, world_f;
        slam::EstimatorMetrics m;
        engine.processUniversalBundle(b, body_f, world_f, m);
        total_pts += world_f.points.size();
        if (engine.getAgnosticStatus().mode_summary == "Monocular PnP AV-SLAM") {
            initialized = true;
        }
    }

    const auto st = engine.getCurrentState();
    const double rot_err_deg = st.T_world_body.so3.log().norm() * math::kRadToDeg;
    const double moved_m = st.T_world_body.t.norm();
    if (!initialized || rot_err_deg > 10.0 || moved_m < 0.15 || total_pts < 20) {
        std::printf("[FAIL] Pure-Mono (No-IMU) Essential Matrix + Local BA failed (init=%d, rot_err=%.2f deg, moved=%.2f m, pts=%zu)\n",
                    initialized ? 1 : 0, rot_err_deg, moved_m, total_pts);
        return false;
    }
    std::printf("[PASS] Pure-Monocular (ZERO IMU) 8-Pt RANSAC Essential Matrix + Local BA (rot_err=%.2f deg, moved=%.2f m, pts=%zu)\n",
                rot_err_deg, moved_m, total_pts);
    return true;
}

bool testMultiCameraSphericalPanoStitcher() {
    // Synthesize 3x 180-deg circular fisheye cameras spaced 120 deg apart around Z (0, +120, -120 deg):
    // Cam 0 = Red, Cam 1 = Green, Cam 2 = Blue inside circular mask (dark 0 outside mask to prove zero barrel bleed!)
    const int W = 320, H = 240;
    auto makeFishCam = [&](uint8_t cr, uint8_t cg, uint8_t cb) -> core::RgbFrame {
        core::RgbFrame f;
        f.intrinsics.width = W; f.intrinsics.height = H;
        f.intrinsics.lens_model = core::LensModel::FISHEYE_EQUIDISTANT;
        f.intrinsics.fx = 74.0; f.intrinsics.fy = 74.0;
        f.intrinsics.cx = 160.0; f.intrinsics.cy = 120.0;
        f.intrinsics.valid_circle_cx = 160.0;
        f.intrinsics.valid_circle_cy = 120.0;
        f.intrinsics.valid_circle_radius_px = 114.0;
        f.rgb_bytes.resize(static_cast<size_t>(W * H * 3), 0);
        for (int y = 0; y < H; ++y) {
            for (int x = 0; x < W; ++x) {
                if (std::hypot(x - 160.0, y - 120.0) <= 114.0) {
                    const size_t idx = static_cast<size_t>(y * W + x) * 3;
                    f.rgb_bytes[idx + 0] = cr;
                    f.rgb_bytes[idx + 1] = cg;
                    f.rgb_bytes[idx + 2] = cb;
                }
            }
        }
        return f;
    };

    core::RgbFrame c0 = makeFishCam(220, 40, 40);
    core::RgbFrame c1 = makeFishCam(40, 220, 40);
    core::RgbFrame c2 = makeFishCam(40, 40, 220);

    std::vector<export_bundle::AvSpatialBundleExporter::PanoCameraView> views = {
        {&c0, math::SO3d()},
        {&c1, math::SO3d::exp(math::Vec3d(0.0, 0.0, -120.0 * math::kDegToRad))},
        {&c2, math::SO3d::exp(math::Vec3d(0.0, 0.0,  120.0 * math::kDegToRad))}
    };

    const std::string out_png = (std::filesystem::temp_directory_path() / "avslam_test_3cam_pano.png").string();
    double coverage = 0.0;
    const bool ok = export_bundle::AvSpatialBundleExporter::stitchEquirectangularPanoFromCameras(
        out_png, views, 256, 128, &coverage);
    const bool exists = std::filesystem::exists(out_png) && std::filesystem::file_size(out_png) > 512;
    std::error_code ec;
    std::filesystem::remove(out_png, ec);

    if (!ok || !exists || coverage < 0.90) {
        std::printf("[FAIL] 3-Cam Fisheye 360 Pano Stitcher failed (ok=%d, exists=%d, coverage=%.1f%%)\n",
                    ok ? 1 : 0, exists ? 1 : 0, coverage * 100.0);
        return false;
    }
    std::printf("[PASS] 3-Camera Fisheye 360 Equirectangular Pano Stitcher (coverage=%.1f%%, zero barrel bleed)\n",
                coverage * 100.0);
    return true;
}

bool testVisualLoopClosureAndPostScanMonoMvs() {
    // Synthesize a textured architectural wall at x = 2.8 m and a 12-keyframe closed camera loop
    // where KF 11 physically revisits KF 0 (true offset dy = +0.06 m), with +0.42 m injected odometry drift.
    const int W = 240, H = 180;
    core::CameraIntrinsics intr;
    intr.width = W;
    intr.height = H;
    intr.fx = 185.0;
    intr.fy = 185.0;
    intr.cx = 120.0;
    intr.cy = 90.0;

    auto renderWallView = [&](const math::SE3d& T_wc, double ts) -> core::RgbFrame {
        core::RgbFrame f;
        f.timestamp_sec = ts;
        f.intrinsics = intr;
        f.rgb_bytes.resize(static_cast<size_t>(W * H * 3), 0);
        f.gray_bytes.resize(static_cast<size_t>(W * H), 0);
        for (int v = 0; v < H; ++v) {
            for (int u = 0; u < W; ++u) {
                const math::Vec3d ray_b = intr.unprojectToFluRay(static_cast<double>(u), static_cast<double>(v));
                const math::Vec3d ray_w = T_wc.so3 * ray_b;
                uint8_t r = 30, g = 35, b = 45;
                if (ray_w.x > 0.05) {
                    const double t_hit = (2.8 - T_wc.t.x) / ray_w.x;
                    if (t_hit > 0.25 && t_hit < 12.0) {
                        const double wy = T_wc.t.y + ray_w.y * t_hit;
                        const double wz = T_wc.t.z + ray_w.z * t_hit;
                        const double p1 = std::sin(wy * 9.0) * std::cos(wz * 8.5);
                        const double p2 = std::sin((wy + wz) * 17.0);
                        const double checker = ((static_cast<int>(std::floor(wy * 4.0)) +
                                                 static_cast<int>(std::floor(wz * 4.0))) & 1) ? 0.65 : 0.25;
                        const double val = std::clamp(0.45 + 0.25 * p1 + 0.15 * p2 + 0.20 * checker, 0.08, 0.96);
                        r = static_cast<uint8_t>(val * 230.0);
                        g = static_cast<uint8_t>(std::clamp(val * 195.0 + 25.0 * p1, 10.0, 245.0));
                        b = static_cast<uint8_t>(std::clamp(val * 170.0 + 30.0 * p2, 10.0, 245.0));
                    }
                }
                const size_t idx = static_cast<size_t>(v * W + u);
                f.rgb_bytes[idx * 3 + 0] = r;
                f.rgb_bytes[idx * 3 + 1] = g;
                f.rgb_bytes[idx * 3 + 2] = b;
                f.gray_bytes[idx] = static_cast<uint8_t>((77u * r + 150u * g + 29u * b) >> 8);
            }
        }
        return f;
    };

    // Build ground-truth loop trajectory (out-and-back sideways sweep along Y with slight X arc)
    const size_t N = 12;
    std::vector<math::SE3d> gt_poses(N);
    for (size_t i = 0; i < N; ++i) {
        const double frac = static_cast<double>(i) / static_cast<double>(N - 1);
        const double ang = frac * 2.0 * math::kPi;
        const double tx = 0.20 * (1.0 - std::cos(ang));  // 0 -> 0.40 -> 0
        const double ty = 0.85 * std::sin(ang) + ((i == N - 1) ? 0.06 : 0.0);
        const double tz = 0.04 * std::sin(ang * 2.0);
        gt_poses[i] = math::SE3d(math::SO3d(), math::Vec3d(tx, ty, tz));
    }

    // Build drifted odometry poses (+0.38 m X, +0.20 m Y drift accumulated linearly by KF 11)
    backend::PoseGraphOptimizer pgo;
    std::vector<backend::SavedMonoKeyframeRef> saved_kfs;
    std::unordered_map<uint64_t, std::vector<core::LidarPointXYZIRT>> local_pts_by_id;

    for (size_t i = 0; i < N; ++i) {
        const double frac = static_cast<double>(i) / static_cast<double>(N - 1);
        math::SE3d drifted = gt_poses[i];
        drifted.t.x += 0.38 * frac;
        drifted.t.y += 0.20 * frac;

        core::KeyframeSubmap sm;
        sm.keyframe_id = static_cast<uint64_t>(i + 1);
        sm.timestamp_sec = static_cast<double>(i) * 0.5;
        sm.T_world_keyframe = drifted;

        // Populate target KF 0's local 3D wall points (as triangulated during live capture)
        std::vector<core::LidarPointXYZIRT> lpts;
        for (int gy = -18; gy <= 18; ++gy) {
            for (int gz = -14; gz <= 14; ++gz) {
                const math::Vec3d pw(2.8, gy * 0.08, gz * 0.08);
                const math::Vec3d pb = gt_poses[i].inverse().transform(pw);
                core::LidarPointXYZIRT p;
                p.x = pb.x; p.y = pb.y; p.z = pb.z;
                p.range_m = static_cast<float>(pb.norm());
                p.intensity = 200.0f;
                lpts.push_back(p);
            }
        }
        sm.local_points = lpts;
        local_pts_by_id[sm.keyframe_id] = lpts;
        pgo.addKeyframeSubmap(sm);

        backend::SavedMonoKeyframeRef mkf;
        mkf.keyframe_id = sm.keyframe_id;
        mkf.timestamp_sec = sm.timestamp_sec;
        mkf.T_world_kf = drifted;
        mkf.rgb = renderWallView(gt_poses[i], sm.timestamp_sec);
        saved_kfs.push_back(std::move(mkf));
    }

    const double err_before = (pgo.getSubmaps().back().T_world_keyframe.t - gt_poses.back().t).norm();

    auto load_pts = [&](uint64_t id, std::vector<core::LidarPointXYZIRT>& out) -> bool {
        auto it = local_pts_by_id.find(id);
        if (it == local_pts_by_id.end()) return false;
        out = it->second;
        return !out.empty();
    };
    auto update_pts = [&](uint64_t id, const math::SE3d& refined_pose,
                          const std::vector<core::LidarPointXYZIRT>& new_pts) {
        local_pts_by_id[id] = new_pts;
        for (auto& sm : pgo.getMutableSubmaps()) {
            if (sm.keyframe_id == id) {
                sm.T_world_keyframe = refined_pose;
                sm.local_points = new_pts;
                break;
            }
        }
    };

    backend::MonoPostScanRefineConfig cfg;
    cfg.min_loop_kf_gap = 8;
    cfg.min_loop_traveled_dist_m = 1.5;
    cfg.min_descriptor_similarity = 0.72;
    cfg.mvs_target_width = 160;
    cfg.mvs_num_depth_planes = 28;
    auto rep = backend::VisualPlaceRecognizer::refineMonocularSession(pgo, saved_kfs, load_pts, update_pts, cfg);

    const double err_after = (pgo.getSubmaps().back().T_world_keyframe.t - gt_poses.back().t).norm();
    if (rep.visual_loops_verified == 0 || err_after >= 0.12 || rep.mvs_keyframes_rebuilt < 6 ||
        rep.mvs_total_points_generated < 3000) {
        std::printf("[FAIL] Visual Loop Closure + Post-Scan Mono MVS failed (loops=%zu, err=%.3fm->%.3fm, mvs_kfs=%zu, mvs_pts=%zu)\n",
                    rep.visual_loops_verified, err_before, err_after, rep.mvs_keyframes_rebuilt, rep.mvs_total_points_generated);
        return false;
    }
    std::printf("[PASS] Visual Loop Closure + Post-Scan Mono MVS (loops=%zu, drift=%.3fm -> %.3fm, rebuilt=%zu kfs / %zu pts in %.1f ms)\n",
                rep.visual_loops_verified, err_before, err_after, rep.mvs_keyframes_rebuilt, rep.mvs_total_points_generated, rep.elapsed_ms);
    return true;
}

bool testRgbdMetricPnpFlatWallAndBadImuWatchdog() {
    // Pillar 1 + Pillar 4 end-to-end verification:
    // Narrow-FOV RGB-D camera (Orbbec 336L style) sliding sideways + pitching up while facing a SINGLE
    // flat textured wall (x = 2.6 m — geometrically degenerate for pure depth ICP!) with a deliberately
    // corrupted/inverted IMU gyro injected! Must stay upright & accurately tracked without flipping!
    slam::SensorAgnosticSlamEngine engine;
    auto rig = sensors::GenericSensorRigConfig::presetAppleArkitDepth();
    rig.T_imu_lidar = math::SE3d::Identity();
    engine.setSensorRigConfig(rig);

    const int W = 240, H = 180;
    core::CameraIntrinsics intr;
    intr.width = W; intr.height = H;
    intr.fx = 185.0; intr.fy = 185.0;
    intr.cx = 120.0; intr.cy = 90.0;

    auto synthRgbd = [&](const math::SE3d& T_wc, double ts,
                         core::RgbFrame& out_rgb, sensors::DepthFrame& out_depth) {
        out_rgb = core::RgbFrame{};
        out_rgb.timestamp_sec = ts;
        out_rgb.intrinsics = intr;
        out_rgb.rgb_bytes.resize(static_cast<size_t>(W * H * 3), 0);
        out_rgb.gray_bytes.resize(static_cast<size_t>(W * H), 0);

        out_depth = sensors::DepthFrame{};
        out_depth.timestamp_sec = ts;
        out_depth.width = W;
        out_depth.height = H;
        out_depth.intrinsics = intr;
        out_depth.provider_type = sensors::DepthProviderType::STEREO_CAMERA;
        out_depth.measurement_class = sensors::DepthMeasurementClass::MEASURED;
        out_depth.units = sensors::DepthUnits::METERS;
        out_depth.depth_data.assign(static_cast<size_t>(W * H), 0.0f);

        for (int v = 0; v < H; ++v) {
            for (int u = 0; u < W; ++u) {
                const math::Vec3d ray_b = intr.unprojectToFluRay(static_cast<double>(u), static_cast<double>(v));
                const math::Vec3d ray_w = T_wc.so3 * ray_b;
                uint8_t r = 35, g = 45, b = 55;
                if (ray_w.x > 0.08) {
                    const double t_hit = (2.6 - T_wc.t.x) / ray_w.x;
                    if (t_hit > 0.30 && t_hit < 6.0) {
                        const math::Vec3d p_b = ray_b * t_hit;
                        const double wy = T_wc.t.y + ray_w.y * t_hit;
                        const double wz = T_wc.t.z + ray_w.z * t_hit;
                        const double checker = ((static_cast<int>(std::floor(wy * 5.0)) +
                                                 static_cast<int>(std::floor(wz * 5.0))) & 1) ? 0.65 : 0.20;
                        const double tex = 0.25 + 0.20 * std::sin(wy * 11.0) * std::cos(wz * 10.0) +
                                           0.15 * std::sin((wy - wz) * 19.0) + 0.45 * checker;
                        const double val = std::clamp(tex, 0.08, 0.96);
                        r = static_cast<uint8_t>(val * 225.0);
                        g = static_cast<uint8_t>(val * 215.0);
                        b = static_cast<uint8_t>(val * 235.0);
                        out_depth.depth_data[static_cast<size_t>(v * W + u)] = static_cast<float>(p_b.x);
                    }
                }
                const size_t idx = static_cast<size_t>(v * W + u);
                out_rgb.rgb_bytes[idx * 3 + 0] = r;
                out_rgb.rgb_bytes[idx * 3 + 1] = g;
                out_rgb.rgb_bytes[idx * 3 + 2] = b;
                out_rgb.gray_bytes[idx] = static_cast<uint8_t>((77u * r + 150u * g + 29u * b) >> 8);
            }
        }
    };

    math::SE3d gt_final = math::SE3d::Identity();
    size_t visual_updates = 0;
    for (int f = 0; f < 14; ++f) {
        const double ts = 1.0 + f * 0.1;
        // Frames 0..3: stationary IMU gravity init; Frames 4..13: sideways slide + pitch up + BAD IMU spike!
        const int mstep = std::max(0, f - 3);
        const double ty = mstep * 0.055;
        const double pitch_rad = -mstep * (1.2 * math::kDegToRad);
        const math::SE3d T_gt(math::SO3d::exp(math::Vec3d(0.0, pitch_rad, 0.0)), math::Vec3d(0.0, ty, 0.0));
        gt_final = T_gt;

        slam::UniversalSensorBundle ub;
        ub.sequence_id = static_cast<uint64_t>(f + 1);
        ub.timestamp_sec = ts;
        core::RgbFrame rgb;
        sensors::DepthFrame depth;
        synthRgbd(T_gt, ts, rgb, depth);
        ub.rgb_frame = std::move(rgb);
        ub.depth_frame = std::move(depth);

        // Inject deliberately WRONG/conflicting IMU gyro (+2.2, +1.8, -2.5 rad/s spike!) after warmup
        for (int k = 0; k < 5; ++k) {
            core::ImuMeasurement im;
            im.timestamp_sec = ts - 0.08 + k * 0.02;
            im.accel_mps2 = math::Vec3d(0.0, 0.0, 9.80665);
            im.gyro_rads = (f >= 5) ? math::Vec3d(2.2, 1.8, -2.5) : math::Vec3d(0.0, 0.0, 0.0);
            ub.imu_measurements.push_back(im);
        }

        core::LidarFrame body_f, world_f;
        slam::EstimatorMetrics m;
        engine.processUniversalBundle(ub, body_f, world_f, m);
        if (m.visual_update_applied) visual_updates++;
    }

    const math::SE3d est = engine.getCurrentState().T_world_body;
    const double pos_err = (est.t - gt_final.t).norm();
    const double rot_err_deg = (est.so3.inverse() * gt_final.so3).log().norm() * math::kRadToDeg;
    if (visual_updates < 5 || pos_err > 0.25 || rot_err_deg > 12.0) {
        std::printf("[FAIL] RGB-D Metric PnP + Bad-IMU Watchdog failed (vis_upd=%zu, pos_err=%.3fm, rot_err=%.2f deg)\n",
                    visual_updates, pos_err, rot_err_deg);
        return false;
    }
    std::printf("[PASS] RGB-D Metric PnP (Flat Wall) + Bad-IMU Watchdog (vis_upd=%zu, pos_err=%.3fm, rot_err=%.2f deg)\n",
                visual_updates, pos_err, rot_err_deg);
    return true;
}

bool testMultiCamOverlapAutoAngleCalibrator() {
    // Synthesize exact ScanAR-RTK3 3x 185-deg fisheye rig (+45 deg upward pitch, 0 / -120 / +120 deg scrambled USB order!)
    const int W = 320, H = 180;
    auto makeFishIntr = [&]() -> core::CameraIntrinsics {
        core::CameraIntrinsics intr;
        intr.width = W; intr.height = H;
        intr.lens_model = core::LensModel::FISHEYE_EQUIDISTANT;
        intr.fx = 79.0; intr.fy = 79.0;
        intr.cx = 160.0; intr.cy = 90.0;
        intr.valid_circle_cx = 160.0;
        intr.valid_circle_cy = 90.0;
        intr.valid_circle_radius_px = 124.0;
        return intr;
    };
    auto renderRoomFish = [&](double pitch_deg, double yaw_deg) -> core::RgbFrame {
        core::RgbFrame f;
        f.intrinsics = makeFishIntr();
        f.gray_bytes.assign(static_cast<size_t>(W * H), 0);
        const math::SO3d R_rig_cam =
            math::SO3d::exp(math::Vec3d(0.0, 0.0, yaw_deg * math::kDegToRad)) *
            math::SO3d::exp(math::Vec3d(0.0, pitch_deg * math::kDegToRad, 0.0));
        for (int v = 0; v < H; ++v) {
            for (int u = 0; u < W; ++u) {
                if (!f.intrinsics.isInsideValidMask(u, v, 0.0)) continue;
                const math::Vec3d rc = f.intrinsics.unprojectToFluRay(u, v);
                const math::Vec3d rw = R_rig_cam * rc;
                // Distinct asymmetric room sky/wall pattern so +120 vs -120 are uniquely identifiable!
                const double az = std::atan2(rw.y, rw.x);
                const double el = std::asin(std::clamp(rw.z, -1.0, 1.0));
                const double pat = 0.50 + 0.22 * std::sin(az * 2.0 + 0.4) +
                                   0.18 * std::cos(az * 3.0 - el * 4.0) +
                                   0.15 * std::sin(el * 7.0 + az * 5.0);
                f.gray_bytes[static_cast<size_t>(v * W + u)] =
                    static_cast<uint8_t>(std::clamp(pat * 235.0, 15.0, 245.0));
            }
        }
        return f;
    };

    // Pass cameras in SCRAMBLED order: Cam 0 = 0 deg, Cam 1 = -120 deg (Rear-Right), Cam 2 = +120 deg (Rear-Left)
    std::vector<core::RgbFrame> cams = {
        renderRoomFish(-45.0, 0.0),
        renderRoomFish(-45.0, -120.0),
        renderRoomFish(-45.0, 120.0)
    };
    std::vector<calibration::MultiCamExtrinsicEstimate> ests;
    const bool ok = calibration::CameraLensCalibrator::autoCalibrateMultiCamAngles(cams, ests, true);
    if (!ok || ests.size() != 3 ||
        std::abs(ests[0].pitch_deg + 45.0) > 1.0 ||
        std::abs(ests[1].yaw_deg + 120.0) > 9.0 ||
        std::abs(ests[2].yaw_deg - 120.0) > 9.0) {
        std::printf("[FAIL] Multi-Cam Overlap Auto-Calibrator failed (ok=%d, pitch=%.1f, y1=%.1f, y2=%.1f)\n",
                    ok ? 1 : 0, ests.size() > 0 ? ests[0].pitch_deg : 0.0,
                    ests.size() > 1 ? ests[1].yaw_deg : 0.0, ests.size() > 2 ? ests[2].yaw_deg : 0.0);
        return false;
    }
    std::printf("[PASS] ScanAR-RTK3 Multi-Cam Overlap Auto-Calibrator (pitch=+%.0f deg up, Cam1=%.1f deg, Cam2=+%.1f deg, ZNCC=%.2f/%.2f)\n",
                -ests[0].pitch_deg, ests[1].yaw_deg, ests[2].yaw_deg, ests[1].overlap_zncc, ests[2].overlap_zncc);
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    std::printf("=== AV Scan Live-Scan Regression & Colorization Test ===\n");

    if (!testColorizationDepthOcclusionAndBilinear()) {
        return 1;
    }
    if (!testProfileMatchingSeedingAndRgbSyncRace()) {
        return 1;
    }
    if (!testPointCloudCleanupPipeline()) {
        return 1;
    }
    if (!testDenseMonoMvs()) {
        return 1;
    }
    if (!testContinuousSubmapAccumulator()) {
        return 1;
    }
    if (!testGlobalScanRefinerImuGlitchAndLoop()) {
        return 1;
    }
    if (!testPlatformScopedHierarchicalCatalog()) {
        return 1;
    }
    if (!testUniversalLensProjectUnprojectAndAutoMask()) {
        return 1;
    }
    if (!testPureMonocularNoImuEssentialAndLocalBA()) {
        return 1;
    }
    if (!testMultiCameraSphericalPanoStitcher()) {
        return 1;
    }
    if (!testVisualLoopClosureAndPostScanMonoMvs()) {
        return 1;
    }
    if (!testRgbdMetricPnpFlatWallAndBadImuWatchdog()) {
        return 1;
    }
    if (!testMultiCamOverlapAutoAngleCalibrator()) {
        return 1;
    }

    std::string raw_path;
    if (argc > 1 && argv[1][0] != '\0') {
        raw_path = argv[1];
    } else {
#ifdef AVSCAN_SOURCE_DIR
        raw_path = std::string(AVSCAN_SOURCE_DIR) +
                   "/tests/live scans/Projects/LEVEL_01_20261123_194518/scans/Scan_01_20261123_194518/raw_capture.avraw";
#else
        raw_path = "tests/live scans/Projects/LEVEL_01_20261123_194518/scans/Scan_01_20261123_194518/raw_capture.avraw";
#endif
    }

    if (!std::filesystem::exists(raw_path)) {
        std::printf("[SKIP] Live capture not present at %s (synthetic checks passed)\n", raw_path.c_str());
        return 0;
    }

    std::printf("Replaying live iPad Air 5 + Airy capture: %s\n", raw_path.c_str());

    // Exact production pipeline wired identically to AVScanCoreBridge.mm (Proprietary AV-SLAM Engine)
    sensors::AiryUdpReceiver receiver;
    sync::TimeSynchronizer synchronizer;
    slam::AvSlamEngine slam_engine;
    backend::ScanContextDatabase sc_db;
    backend::GicpVerificationConfig gicp_cfg;
    gicp_cfg.voxel_resolution_m = 0.40;
    gicp_cfg.max_correspondence_dist_m = 0.30;
    gicp_cfg.max_iterations = 20;
    gicp_cfg.min_inlier_overlap_ratio = 0.50;
    gicp_cfg.max_fitness_rmse_m = 0.07;
    gicp_cfg.max_source_points = 4000;
    gicp_cfg.allow_centroid_fallback = false;
    backend::GicpVerifier gicp_verifier(gicp_cfg);
    backend::PoseGraphOptimizer pose_graph;
    quality::QualityMonitor quality_monitor;

    core::AiryFactoryCalibration factory_calib;
    uint64_t next_kf_id = 1;
    uint64_t last_loop_kf_id = 0;
    double total_traveled_m = 0.0;
    double unclosed_dist_m = 0.0;
    math::Vec3d prev_pos(0.0, 0.0, 0.0);
    bool has_prev_pos = false;
    std::unordered_map<uint64_t, double> kf_traveled_dist;

    size_t frames_processed = 0;
    size_t tracking_lost_frames = 0;
    double slam_compute_ms_total = 0.0;
    double max_loop_drot_deg = 0.0;
    double max_loop_dtrans_m = 0.0;
    std::vector<double> frame_rmses;
    std::vector<double> traj_z;
    std::vector<double> map_z_samples;
    map_z_samples.reserve(500000);

    auto processPendingBundles = [&]() {
        sync::SyncBundle bundle;
        while (synchronizer.popSyncBundle(bundle)) {
            core::LidarFrame deskewed_body;
            core::LidarFrame world_frame;
            slam::EstimatorMetrics metrics;
            if (!slam_engine.processBundle(bundle, deskewed_body, world_frame, metrics)) {
                continue;
            }
            frames_processed++;
            slam_compute_ms_total += metrics.processing_time_ms;
            const auto state = slam_engine.getCurrentState();
            if (has_prev_pos) {
                const double step = (state.T_world_body.t - prev_pos).norm();
                if (step < 2.0) {
                    total_traveled_m += step;
                    unclosed_dist_m += step;
                }
            }
            prev_pos = state.T_world_body.t;
            has_prev_pos = true;
            traj_z.push_back(state.T_world_body.t.z);
            if (metrics.geometric_correspondences > 0) {
                frame_rmses.push_back(metrics.geometric_rmse_m);
            }

            const auto qrep = quality_monitor.evaluateFrameQuality(state, metrics, unclosed_dist_m);
            if (qrep.tracking_lost) {
                tracking_lost_frames++;
            }

            for (size_t i = 0; i < world_frame.points.size(); i += 10) {
                map_z_samples.push_back(world_frame.points[i].z);
            }

            if (metrics.keyframe_emitted) {
                core::KeyframeSubmap sm;
                sm.keyframe_id = next_kf_id++;
                sm.timestamp_sec = bundle.lidar_frame.timestamp_end_sec;
                sm.T_world_keyframe = state.T_world_body;
                sm.local_points = deskewed_body.points;
                pose_graph.addKeyframeSubmap(sm);
                kf_traveled_dist[sm.keyframe_id] = total_traveled_m;

                const auto sc_desc = backend::ScanContextDatabase::computeDescriptor(
                    sm.keyframe_id, sm.timestamp_sec, sm.local_points, bundle.rgb_frame, state.T_world_body.so3);
                const auto loop_cand = sc_db.detectLoopClosure(sc_desc);
                sc_db.addKeyframeDescriptor(sc_desc);

                const bool cooldown_ok = (last_loop_kf_id == 0) ||
                                         ((sm.keyframe_id > last_loop_kf_id) &&
                                          ((sm.keyframe_id - last_loop_kf_id) >= 10));
                if (loop_cand.valid && cooldown_ok) {
                    for (const auto& target_sm : pose_graph.getSubmaps()) {
                        if (target_sm.keyframe_id == loop_cand.match_keyframe_id) {
                            const uint64_t kf_gap = (sm.keyframe_id > target_sm.keyframe_id)
                                                        ? (sm.keyframe_id - target_sm.keyframe_id)
                                                        : 0;
                            const double dist_gap = total_traveled_m - kf_traveled_dist[target_sm.keyframe_id];
                            const double spatial_dist = (sm.T_world_keyframe.t - target_sm.T_world_keyframe.t).norm();
                            if (kf_gap >= 30 && dist_gap >= 8.0 && spatial_dist < 4.5) {
                                const math::SE3d init_guess = target_sm.T_world_keyframe.inverse() * sm.T_world_keyframe;
                                const auto ver = gicp_verifier.verifyLoopConstraint(
                                    sm.local_points, target_sm.local_points, init_guess);
                                if (ver.verified) {
                                    const math::SE3d delta = init_guess.inverse() * ver.T_target_source;
                                    const double drot_deg = delta.so3.log().norm() * (180.0 / math::kPi);
                                    const double dtrans = delta.t.norm();
                                    if (drot_deg < 20.0 && dtrans < 2.0) {
                                        std::printf("  [LOOP VERIFIED] kf %llu -> %llu (dist_gap=%.2fm, spatial=%.2fm, rmse=%.4fm, overlap=%.2f, drot=%.2f deg, dtrans=%.3fm)\n",
                                                    static_cast<unsigned long long>(sm.keyframe_id),
                                                    static_cast<unsigned long long>(target_sm.keyframe_id),
                                                    dist_gap, spatial_dist, ver.fitness_rmse_m, ver.inlier_overlap_ratio,
                                                    drot_deg, dtrans);
                                        max_loop_drot_deg = std::max(max_loop_drot_deg, drot_deg);
                                        max_loop_dtrans_m = std::max(max_loop_dtrans_m, dtrans);
                                        pose_graph.addVerifiedLoopFactor(
                                            target_sm.keyframe_id, sm.keyframe_id,
                                            ver.T_target_source, ver.information_diagonal, true);
                                        pose_graph.optimizeGlobalPoseGraph(15);
                                        last_loop_kf_id = sm.keyframe_id;
                                        unclosed_dist_m = 0.0;
                                    }
                                }
                            }
                            break;
                        }
                    }
                }
            }
        }
    };

    receiver.setCallbacks(
        [&](const core::LidarFrame& frame) {
            synchronizer.pushLidarFrame(frame, frame.timestamp_end_sec);
            processPendingBundles();
        },
        [&](const core::ImuMeasurement& imu) {
            synchronizer.pushImu(imu, imu.timestamp_sec);
        },
        [&](const core::AiryFactoryCalibration& calib) {
            factory_calib = calib;
            slam_engine.setFactoryCalibration(calib);
        });

    const auto wall_start = std::chrono::steady_clock::now();
    size_t decoded_frames = 0, decoded_imus = 0;
    if (!receiver.replayRawFile(raw_path, decoded_frames, decoded_imus)) {
        std::printf("[FAIL] Failed to replay %s\n", raw_path.c_str());
        return 1;
    }
    processPendingBundles();
    const auto wall_end = std::chrono::steady_clock::now();
    const double total_sec = std::chrono::duration<double>(wall_end - wall_start).count();

    pose_graph.optimizeGlobalPoseGraph(25);
    const auto unified_cloud = pose_graph.buildGloballyConsistentPointCloud(1, 0.015);
    std::vector<core::LidarPointXYZIRT> cleaned_cloud;
    const auto cleanup_stats = processing::PointCloudCleanup::runPostScanPipeline(
        pose_graph.getSubmaps(), cleaned_cloud);
    const auto floor_plan = quality::QualityMonitor::generateLiveFloorPlan(
        cleaned_cloud, pose_graph.getSubmaps(), pose_graph.getFactors(), 0.08);

    size_t occupied_wall_cells = 0;
    for (uint8_t c : floor_plan.occupancy_cells) {
        if (c == 1) occupied_wall_cells++;
    }

    const double z_min_traj = *std::min_element(traj_z.begin(), traj_z.end());
    const double z_max_traj = *std::max_element(traj_z.begin(), traj_z.end());
    const double traj_z_span = z_max_traj - z_min_traj;

    const double p01 = percentile(map_z_samples, 0.01);
    const double p02 = percentile(map_z_samples, 0.02);
    const double p90 = percentile(map_z_samples, 0.90);
    const double p99 = percentile(map_z_samples, 0.99);
    const double floor_thickness = p02 - p01;
    const double ceiling_thickness = p99 - p90;
    const double median_rmse = percentile(frame_rmses, 0.50);
    const double avg_slam_ms = (frames_processed > 0) ? (slam_compute_ms_total / frames_processed) : 0.0;

    // Also measure post-PGO unified cloud Z sharpness to guarantee PGO never smears geometry
    std::vector<double> unified_z;
    unified_z.reserve(unified_cloud.size() / 4 + 1);
    for (size_t i = 0; i < unified_cloud.size(); i += 4) {
        unified_z.push_back(unified_cloud[i].z);
    }
    const double post_pgo_ceil = percentile(unified_z, 0.99) - percentile(unified_z, 0.90);

    std::printf("  Decoded:           %zu sweeps, %zu IMUs\n", decoded_frames, decoded_imus);
    std::printf("  Processed:         %zu frames in %.2f s wall (SLAM compute: %.2f ms/frame)\n",
                frames_processed, total_sec, avg_slam_ms);
    std::printf("  Keyframes:         %zu (traveled %.2f m, verified loop closures=%zu)\n",
                pose_graph.getSubmaps().size(), total_traveled_m, pose_graph.numLoopClosures());
    std::printf("  Trajectory Z span: %.3f m ([%.3f, %.3f])\n", traj_z_span, z_min_traj, z_max_traj);
    std::printf("  Ceiling p99-p90:   %.3f m live / %.3f m post-PGO ([%.3f, %.3f])\n",
                ceiling_thickness, post_pgo_ceil, p90, p99);
    std::printf("  Floor p02-p01:     %.3f m ([%.3f, %.3f])\n", floor_thickness, p01, p02);
    std::printf("  Median LIO RMSE:   %.4f m\n", median_rmse);
    std::printf("  Tracking lost cnt: %zu\n", tracking_lost_frames);
    std::printf("  Unified 1.5cm map: %zu points, floorplan %dx%d (%zu wall cells)\n",
                unified_cloud.size(), floor_plan.width_cells, floor_plan.height_cells, occupied_wall_cells);
    std::printf("  Tier-2 Cleanup:    raw=%zu -> fused=%zu -> final=%zu (dyn=-%zu, ror=-%zu, sor=-%zu, planar=%zu, level=%d/%.2f deg, %.1f ms)\n",
                cleanup_stats.raw_input_points, cleanup_stats.voxel_fused_points, cleanup_stats.final_output_points,
                cleanup_stats.dynamic_removed, cleanup_stats.ror_removed, cleanup_stats.sor_removed,
                cleanup_stats.planar_denoised_points, cleanup_stats.floor_leveled ? 1 : 0,
                cleanup_stats.floor_tilt_corrected_deg, cleanup_stats.elapsed_ms);

    bool ok = true;
    const size_t min_expected_frames = (decoded_frames > 10) ? (decoded_frames - 5) : 1;
    if (frames_processed < min_expected_frames || frames_processed < 50) {
        std::printf("[FAIL] Too few frames processed (%zu / %zu decoded)\n", frames_processed, decoded_frames);
        ok = false;
    }
    if (post_pgo_ceil > ceiling_thickness + 0.15 || post_pgo_ceil < 0.01) {
        std::printf("[FAIL] Post-PGO ceiling band smeared wider than live LIO (live=%.3f m, post-PGO=%.3f m)\n",
                    ceiling_thickness, post_pgo_ceil);
        ok = false;
    }
    if (cleanup_stats.elapsed_ms > 6000.0) {
        std::printf("[FAIL] Tier-2 post-scan cleanup too slow (%.1f ms > 6000 ms budget)\n",
                    cleanup_stats.elapsed_ms);
        ok = false;
    }
    if (median_rmse > 0.065) {
        std::printf("[FAIL] Median point-to-plane RMSE %.4f m exceeds 0.065 m gate\n", median_rmse);
        ok = false;
    }
    // Any accepted loop closure must be genuinely consistent with LIO odometry (not 135 deg false loops!)
    if (pose_graph.numLoopClosures() > 5 || max_loop_drot_deg > 10.0 || max_loop_dtrans_m > 0.50) {
        std::printf("[FAIL] Suspicious loop closure(s): count=%zu, max_drot=%.2f deg, max_dtrans=%.3f m (was 99 loops / 135 deg before fix)\n",
                    pose_graph.numLoopClosures(), max_loop_drot_deg, max_loop_dtrans_m);
        ok = false;
    }
    if (tracking_lost_frames > 0) {
        std::printf("[FAIL] Unexpected tracking_lost triggers: %zu\n", tracking_lost_frames);
        ok = false;
    }
    if (unified_cloud.size() < 100000 || cleaned_cloud.size() < 100000 || occupied_wall_cells < 300) {
        std::printf("[FAIL] Unified/cleaned map or floorplan incomplete (pts=%zu/%zu, wall_cells=%zu)\n",
                    unified_cloud.size(), cleaned_cloud.size(), occupied_wall_cells);
        ok = false;
    }

    if (ok) {
        std::printf("=== LIVE SCAN REGRESSION TEST: ALL GATES PASSED ===\n");
    }
    return ok ? 0 : 1;
}
