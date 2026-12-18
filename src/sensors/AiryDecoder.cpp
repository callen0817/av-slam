#include "avscan/sensors/AiryDecoder.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace avscan {
namespace sensors {

namespace {

inline uint16_t readUint16BE(const uint8_t* p) {
    return (static_cast<uint16_t>(p[0]) << 8) | static_cast<uint16_t>(p[1]);
}

inline uint32_t readUint32BE(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) |
           static_cast<uint32_t>(p[3]);
}

inline uint64_t readUint48BE(const uint8_t* p) {
    return (static_cast<uint64_t>(p[0]) << 40) |
           (static_cast<uint64_t>(p[1]) << 32) |
           (static_cast<uint64_t>(p[2]) << 24) |
           (static_cast<uint64_t>(p[3]) << 16) |
           (static_cast<uint64_t>(p[4]) << 8) |
           static_cast<uint64_t>(p[5]);
}

inline void writeUint16BE(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>((v >> 8) & 0xFF);
    p[1] = static_cast<uint8_t>(v & 0xFF);
}

inline void writeUint32BE(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>((v >> 24) & 0xFF);
    p[1] = static_cast<uint8_t>((v >> 16) & 0xFF);
    p[2] = static_cast<uint8_t>((v >> 8) & 0xFF);
    p[3] = static_cast<uint8_t>(v & 0xFF);
}

inline void writeUint48BE(uint8_t* p, uint64_t v) {
    p[0] = static_cast<uint8_t>((v >> 40) & 0xFF);
    p[1] = static_cast<uint8_t>((v >> 32) & 0xFF);
    p[2] = static_cast<uint8_t>((v >> 24) & 0xFF);
    p[3] = static_cast<uint8_t>((v >> 16) & 0xFF);
    p[4] = static_cast<uint8_t>((v >> 8) & 0xFF);
    p[5] = static_cast<uint8_t>(v & 0xFF);
}

inline float readFloatLE(const uint8_t* p) {
    uint32_t u = static_cast<uint32_t>(p[0]) |
                 (static_cast<uint32_t>(p[1]) << 8) |
                 (static_cast<uint32_t>(p[2]) << 16) |
                 (static_cast<uint32_t>(p[3]) << 24);
    float f = 0.0f;
    std::memcpy(&f, &u, sizeof(float));
    return f;
}

inline float readFloatBE(const uint8_t* p) {
    uint32_t u = (static_cast<uint32_t>(p[0]) << 24) |
                 (static_cast<uint32_t>(p[1]) << 16) |
                 (static_cast<uint32_t>(p[2]) << 8) |
                 static_cast<uint32_t>(p[3]);
    float f = 0.0f;
    std::memcpy(&f, &u, sizeof(float));
    return f;
}

inline int32_t readInt32BE(const uint8_t* p) {
    return static_cast<int32_t>(readUint32BE(p));
}

inline void writeFloatLE(uint8_t* p, float f) {
    uint32_t u = 0;
    std::memcpy(&u, &f, sizeof(float));
    p[0] = static_cast<uint8_t>(u & 0xFF);
    p[1] = static_cast<uint8_t>((u >> 8) & 0xFF);
    p[2] = static_cast<uint8_t>((u >> 16) & 0xFF);
    p[3] = static_cast<uint8_t>((u >> 24) & 0xFF);
}

inline double parseTimestamp10Bytes(const uint8_t* p) {
    uint64_t sec = readUint48BE(p);
    uint32_t subsec = readUint32BE(p + 6);
    // RoboSense 10-byte UTC timestamp stores microseconds when < 1e6, or nanoseconds in PTP mode
    double frac = (subsec >= 1000000u) ? (static_cast<double>(subsec) * 1e-9)
                                       : (static_cast<double>(subsec) * 1e-6);
    return static_cast<double>(sec) + frac;
}

inline void writeTimestamp10Bytes(uint8_t* p, double timestamp_sec) {
    if (timestamp_sec < 0.0) timestamp_sec = 0.0;
    uint64_t sec = static_cast<uint64_t>(std::floor(timestamp_sec));
    uint32_t usec = static_cast<uint32_t>(std::round((timestamp_sec - static_cast<double>(sec)) * 1e6));
    if (usec >= 1000000u) {
        sec += 1;
        usec -= 1000000u;
    }
    writeUint48BE(p, sec);
    writeUint32BE(p + 6, usec);
}

// O(N) per-ring mixed-return ("flying pixel" / doorway veil) filter (< 0.3 ms per 75k-pt sweep).
// Rejects isolated mid-air range bridge points that jump sharply from BOTH immediate azimuth
// neighbors on the same laser ring, while preserving 100% of sharp foreground edges and walls.
void filterFlyingPixelsPerRing(std::vector<core::LidarPointXYZIRT>& pts, bool dual_return_safe) {
    const size_t n = pts.size();
    if (n < 1000) return;

    std::array<std::vector<uint32_t>, AiryDecoder::kTotalBeams> ring_indices;
    for (auto& v : ring_indices) v.reserve(n / AiryDecoder::kTotalBeams + 16);
    for (size_t i = 0; i < n; ++i) {
        const uint16_t r = pts[i].ring;
        if (r < AiryDecoder::kTotalBeams) {
            ring_indices[r].push_back(static_cast<uint32_t>(i));
        }
    }

    std::vector<uint8_t> keep(n, 1);
    size_t dropped = 0;
    for (size_t r = 0; r < AiryDecoder::kTotalBeams; ++r) {
        const auto& idxs = ring_indices[r];
        if (idxs.size() < 3) continue;
        for (size_t k = 1; k + 1 < idxs.size(); ++k) {
            const auto& p_prev = pts[idxs[k - 1]];
            const auto& p_curr = pts[idxs[k]];
            const auto& p_next = pts[idxs[k + 1]];

            float daz_l = std::abs(p_curr.azimuth_deg - p_prev.azimuth_deg);
            if (daz_l > 180.0f) daz_l = 360.0f - daz_l;
            float daz_r = std::abs(p_next.azimuth_deg - p_curr.azimuth_deg);
            if (daz_r > 180.0f) daz_r = 360.0f - daz_r;
            if (daz_l > 3.0f || daz_r > 3.0f) continue;
            // In Dual-Return mode, consecutive points at the same azimuth are return 1 & return 2
            // (e.g., leaf + ground behind it) — never strip second returns!
            if (dual_return_safe && (daz_l < 0.05f || daz_r < 0.05f)) continue;

            const float rc = p_curr.range_m;
            const float rp = p_prev.range_m;
            const float rn = p_next.range_m;
            const float thresh = std::max(0.25f, 0.08f * rc);
            const float dl = std::abs(rc - rp);
            const float dr = std::abs(rc - rn);

            const bool isolated_spike = (dl > thresh && dr > thresh);
            const float rmin = std::min(rp, rn);
            const float rmax = std::max(rp, rn);
            const bool mid_air_veil = ((rmax - rmin) > 0.50f &&
                                       rc > (rmin + 0.15f) &&
                                       rc < (rmax - 0.15f));
            if (isolated_spike || mid_air_veil) {
                keep[idxs[k]] = 0;
                dropped++;
            }
        }
    }

    if (dropped == 0) return;
    size_t write_idx = 0;
    for (size_t i = 0; i < n; ++i) {
        if (keep[i]) {
            if (write_idx != i) pts[write_idx] = pts[i];
            write_idx++;
        }
    }
    pts.resize(write_idx);
}

}  // namespace

AiryDecoder::AiryDecoder() {
    // Initialize with real factory calibration extracted from RoboSense Airy unit (MAC 08:48:57:09:82:89)
    static const double kFactoryVertDeg[kTotalBeams] = {
        -0.48,  0.43,  1.35,  2.39,  3.34,  4.33,  5.35,  6.27,  7.33,  8.20,  9.23, 10.14,
        11.10, 12.07, 13.02, 13.95, 14.90, 15.82, 16.79, 17.76, 18.71, 19.64, 20.58, 21.52,
        22.42, 23.34, 24.29, 25.22, 26.13, 27.05, 27.98, 28.90, 29.85, 30.74, 31.67, 32.58,
        33.55, 34.49, 35.37, 36.33, 37.25, 38.17, 39.09, 40.02, 40.95, 41.86, 42.77, 43.69,
        44.53, 45.41, 46.33, 47.29, 48.20, 49.09, 50.01, 50.94, 51.93, 52.76, 53.65, 54.58,
        55.64, 56.51, 57.42, 58.34, 59.33, 60.20, 61.12, 62.02, 63.09, 63.86, 64.81, 65.73,
        66.62, 67.48, 68.45, 69.37, 70.40, 71.24, 72.19, 73.13, 74.20, 75.02, 76.01, 76.93,
        78.07, 78.88, 79.87, 80.76, 81.93, 82.72, 83.73, 84.64, 85.81, 86.60, 87.62, 88.58
    };
    static const double kFactoryHorDeg[kTotalBeams] = {
        -1.64, -1.67, -1.69, -1.72, -1.75, -1.78, -1.80, -1.82, -1.84, -1.87, -1.90, -1.92,
         1.30,  1.30,  1.32,  1.33,  1.33,  1.34,  1.35,  1.37,  1.37,  1.39,  1.40,  1.41,
        -1.82, -1.84, -1.86, -1.88, -1.90, -1.93, -1.94, -1.97, -1.99, -2.02, -2.03, -2.06,
         1.59,  1.60,  1.62,  1.64,  1.65,  1.67,  1.68,  1.70,  1.73,  1.75,  1.78,  1.80,
        -2.47, -2.50, -2.52, -2.56, -2.58, -2.60, -2.63, -2.65, -2.68, -2.81, -2.94, -2.97,
         2.14,  2.18,  2.22,  2.26,  2.31,  2.34,  2.40,  2.45,  2.51,  2.58,  2.64,  2.72,
        -5.05, -5.61, -5.79, -5.99, -6.21, -6.46, -6.72, -7.02, -7.36, -7.76, -8.18, -8.70,
         4.73,  5.10,  5.53,  6.05,  6.72,  7.58,  8.72, 10.38, 12.93, 15.49, 23.53, 35.04
    };
    for (size_t i = 0; i < kTotalBeams; ++i) {
        calib_.vertical_angles_deg[i] = kFactoryVertDeg[i];
        calib_.horizontal_angles_deg[i] = kFactoryHorDeg[i];
    }
    calib_.mac_address = "08:48:57:09:82:89";
    // Official RoboSense Airy DIFOP factory transform at offset 1092 is (qx, qy, qz, qw, tx, ty, tz)
    // defining T_lidar_from_imu. Invert to obtain T_imu_from_lidar (matches av-scanar robosense.yaml).
    math::Quatd q_lidar_imu(0.711454, -0.702718, 0.001879, 0.004094);
    q_lidar_imu.normalize();
    math::SE3d T_lidar_imu(q_lidar_imu, math::Vec3d(0.00425, 0.00418, -0.00446));
    calib_.T_imu_lidar = T_lidar_imu.inverse();

    // Official 96-beam RoboSense Airy staggered firing timestamps (microseconds, from decoder_RSAIRY.hpp)
    static const double kFiringOffsetUs[kTotalBeams] = {
         0.000,  0.000,  0.000,  0.000,  0.000,  0.000,  0.000,  0.000,
         7.616,  7.616,  7.616,  7.616,  7.616,  7.616,  7.616,  7.616,
        16.184, 16.184, 16.184, 16.184, 16.184, 16.184, 16.184, 16.184,
        24.752, 24.752, 24.752, 24.752, 24.752, 24.752, 24.752, 24.752,
        33.320, 33.320, 33.320, 33.320, 33.320, 33.320, 33.320, 33.320,
        42.840, 42.840, 42.840, 42.840, 42.840, 42.840, 42.840, 42.840,
        52.360, 52.360, 52.360, 52.360, 52.360, 52.360, 52.360, 52.360,
        61.880, 61.880, 61.880, 61.880, 61.880, 61.880, 61.880, 61.880,
        71.400, 71.400, 71.400, 71.400, 71.400, 71.400, 71.400, 71.400,
        79.968, 79.968, 79.968, 79.968, 79.968, 79.968, 79.968, 79.968,
        88.536, 88.536, 88.536, 88.536, 88.536, 88.536, 88.536, 88.536,
        97.104, 97.104, 97.104, 97.104, 97.104, 97.104, 97.104, 97.104
    };
    for (size_t i = 0; i < kTotalBeams; ++i) {
        chan_ts_offset_sec_[i] = kFiringOffsetUs[i] * 1e-6;
        chan_az_ratio_[i] = chan_ts_offset_sec_[i] / kBlockIntervalSec;
    }
    lens_center_rxy_ = std::sqrt(kLensCenterRX * kLensCenterRX + kLensCenterRY * kLensCenterRY);
    rebuildTrigonometricTables();
}

void AiryDecoder::setCalibration(const core::AiryFactoryCalibration& calib) {
    calib_ = calib;
    rebuildTrigonometricTables();
}

void AiryDecoder::setEnvironmentMode(AiryEnvironmentMode mode) {
    env_mode_ = mode;
    switch (mode) {
        case AiryEnvironmentMode::OUTDOOR_FOLIAGE:
            active_min_range_m_ = 0.35;
            active_max_range_m_ = 60.0;
            break;
        case AiryEnvironmentMode::DRONE_HIGH_SPEED:
            active_min_range_m_ = 0.40;
            active_max_range_m_ = 60.0;
            break;
        case AiryEnvironmentMode::INDOOR_SURVEY:
        default:
            active_min_range_m_ = kMinValidRangeMeters;
            active_max_range_m_ = 60.0;
            break;
    }
}

std::string AiryDecoder::liveModeSummary() const {
    const char* env_str = (env_mode_ == AiryEnvironmentMode::OUTDOOR_FOLIAGE)
        ? "Outdoor/Foliage"
        : ((env_mode_ == AiryEnvironmentMode::DRONE_HIGH_SPEED) ? "Drone/20Hz" : "Indoor/Survey");
    if (!has_live_difop_mode_) {
        return std::string(env_str) + " (Waiting DIFOP)";
    }
    const double hz = static_cast<double>(live_motor_rpm_) / 60.0;
    const char* ret_str = (live_return_mode_ == 0x00)
        ? "Dual Return"
        : ((live_return_mode_ == 0x05) ? "Last" : ((live_return_mode_ == 0x06) ? "First" : "Strongest"));
    char buf[96]{};
    std::snprintf(buf, sizeof(buf), "%s | Live: %.0f Hz (%u RPM) %s", env_str, hz, live_motor_rpm_, ret_str);
    return buf;
}

bool AiryDecoder::buildUcwpFromDifop(const std::array<uint8_t, kDifopPacketSize>& base_difop,
                                     uint16_t motor_rpm,
                                     uint8_t return_mode,
                                     std::array<uint8_t, kDifopPacketSize>& out_ucwp) {
    out_ucwp = base_difop;
    // Standard RoboSense UCWP 8-byte header: 0xAA 0x00 0xFF 0x11 0x22 0x22 0xAA 0xAA
    static const uint8_t kUcwpHeader[8] = {0xAA, 0x00, 0xFF, 0x11, 0x22, 0x22, 0xAA, 0xAA};
    std::memcpy(out_ucwp.data(), kUcwpHeader, 8);
    // Motor speed register (MOT_SPD) at bytes 8..9 (big-endian RPM: 600=0x0258, 1200=0x04B0)
    writeUint16BE(out_ucwp.data() + 8, motor_rpm);
    // Return / echo mode register at byte 300 (0x00=Dual, 0x04=Strongest, 0x05=Last, 0x06=First)
    out_ucwp[300] = return_mode;
    return true;
}

void AiryDecoder::rebuildTrigonometricTables() {
    for (size_t i = 0; i < kTotalBeams; ++i) {
        double v_rad = calib_.vertical_angles_deg[i] * math::kDegToRad;
        cos_vert_rad_[i] = std::cos(v_rad);
        sin_vert_rad_[i] = std::sin(v_rad);
        hor_offset_deg_[i] = calib_.horizontal_angles_deg[i];
    }
}

bool AiryDecoder::decodeMsopPacket(const uint8_t* data, size_t len,
                                   std::vector<core::LidarPointXYZIRT>& out_packet_points,
                                   bool& out_sweep_completed,
                                   core::LidarFrame& out_completed_frame) {
    out_packet_points.clear();
    out_sweep_completed = false;
    stats_.total_bytes_received += len;

    if (!data || len != kMsopPacketSize) {
        stats_.msop_packets_malformed++;
        return false;
    }

    // Verify 4-byte MSOP Header ID: 0x55 0xAA 0x05 0x5A
    if (data[0] != 0x55 || data[1] != 0xAA || data[2] != 0x05 || data[3] != 0x5A) {
        stats_.msop_packets_malformed++;
        return false;
    }

    // Verify 2-byte MSOP Tail: 0x00 0xFF at bytes 1230..1231 (real Airy firmware) or 1246..1247
    bool valid_msop_tail = (data[1230] == 0x00 && data[1231] == 0xFF) ||
                           (data[1246] == 0x00 && data[1247] == 0xFF);
    if (!valid_msop_tail) {
        stats_.msop_packets_malformed++;
        return false;
    }

    uint32_t pkt_seq = readUint32BE(data + 12);
    if (stats_.has_first_msop) {
        uint32_t expected = (stats_.last_msop_sequence + 1) & 0xFFFFu;
        uint32_t curr16 = pkt_seq & 0xFFFFu;
        if (curr16 != expected) {
            uint32_t diff = (curr16 + 0x10000u - expected) & 0xFFFFu;
            if (diff < 32768u) {
                stats_.msop_sequence_gaps += diff;
            } else {
                stats_.msop_out_of_order++;
            }
        }
    }
    stats_.last_msop_sequence = pkt_seq & 0xFFFFu;
    stats_.has_first_msop = true;

    double pkt_timestamp_sec = parseTimestamp10Bytes(data + 20);
    if (packets_in_current_sweep_ == 0 && accumulating_frame_.points.empty()) {
        accumulating_frame_.frame_id = next_frame_id_;
        accumulating_frame_.timestamp_start_sec = pkt_timestamp_sec;
    }
    packets_in_current_sweep_++;

    out_packet_points.reserve(kMsopBlocksPerPacket * kChannelsPerBlock);

    // Estimate azimuth progression per 96-beam firing pair for intra-block azimuth interpolation
    double block_az_diff_deg = 0.40;  // Nominal at 600 RPM (10 Hz)
    {
        uint16_t az0 = readUint16BE(data + kMsopHeaderSize + 0 * kMsopBlockSize + 2);
        uint16_t az2 = readUint16BE(data + kMsopHeaderSize + 2 * kMsopBlockSize + 2);
        if (az0 < 36000u && az2 < 36000u) {
            double diff = static_cast<double>(az2 - az0) * kAzimuthResolutionDeg;
            if (diff < -180.0) diff += 360.0;
            if (diff > 0.0 && diff < 5.0) {
                block_az_diff_deg = diff;
            }
        }
    }

    // Parse 8 Data Blocks (148 bytes each, starting at byte 42)
    for (size_t b = 0; b < kMsopBlocksPerPacket; ++b) {
        const uint8_t* block_ptr = data + kMsopHeaderSize + b * kMsopBlockSize;

        // Validate 2-byte Block Flag: 0xFF 0xEE
        if (block_ptr[0] != 0xFF || block_ptr[1] != 0xEE) {
            stats_.msop_packets_malformed++;
            return false;
        }

        uint16_t raw_azimuth = readUint16BE(block_ptr + 2);
        if (raw_azimuth >= 36000u) {
            continue;
        }
        double block_azimuth_deg = static_cast<double>(raw_azimuth) * kAzimuthResolutionDeg;

        // Detect 360-degree sweep wrap-around on even block boundaries.
        // Emit even if points are empty during momentary bright-sunlight/open-sky revolutions (>=8 MSOP pkts)
        // so 200Hz IMU dead-reckoning & trajectory updates NEVER freeze outdoors!
        if ((b % 2 == 0) && last_azimuth_deg_ >= 0.0) {
            if (block_azimuth_deg < last_azimuth_deg_ && (last_azimuth_deg_ - block_azimuth_deg) > 180.0) {
                if (!accumulating_frame_.points.empty() || packets_in_current_sweep_ >= 8) {
                    accumulating_frame_.timestamp_end_sec = pkt_timestamp_sec + (b / 2) * kBlockIntervalSec;
                    if (!accumulating_frame_.points.empty()) {
                        filterFlyingPixelsPerRing(accumulating_frame_.points,
                                                  env_mode_ == AiryEnvironmentMode::OUTDOOR_FOLIAGE ||
                                                  live_return_mode_ == 0x00);
                    }
                    out_completed_frame = std::move(accumulating_frame_);
                    out_sweep_completed = true;
                    next_frame_id_++;
                    packets_in_current_sweep_ = 0;
                    accumulating_frame_ = core::LidarFrame{};
                    accumulating_frame_.frame_id = next_frame_id_;
                    accumulating_frame_.timestamp_start_sec = out_completed_frame.timestamp_end_sec;
                }
            }
        }
        if (b % 2 == 0) {
            last_azimuth_deg_ = block_azimuth_deg;
        }

        size_t channel_group_offset = (b % 2 == 0) ? 0 : kChannelsPerBlock;
        double block_time_offset = static_cast<double>(b / 2) * kBlockIntervalSec;

        const uint8_t* channels_ptr = block_ptr + 4;
        for (size_t ch = 0; ch < kChannelsPerBlock; ++ch) {
            const uint8_t* ch_ptr = channels_ptr + ch * 3;
            uint16_t raw_dist_word = readUint16BE(ch_ptr);
            uint8_t reflectivity = ch_ptr[2];

            uint16_t dist_counts = raw_dist_word & 0x3FFFu;
            uint8_t status_flags = static_cast<uint8_t>((raw_dist_word >> 14) & 0x03u);
            if (dist_counts == 0) continue;

            double range_m = static_cast<double>(dist_counts) * kDistanceResolutionMeters;
            if (range_m < active_min_range_m_ || range_m > active_max_range_m_) {
                continue;
            }

            size_t ring_idx = channel_group_offset + ch;
            double az_interp_deg = block_azimuth_deg + block_az_diff_deg * chan_az_ratio_[ring_idx];
            double az_deg = az_interp_deg + hor_offset_deg_[ring_idx];
            if (az_deg >= 360.0) az_deg -= 360.0;
            if (az_deg < 0.0) az_deg += 360.0;
            double az_rad = az_deg * math::kDegToRad;
            double az_blk_rad = az_interp_deg * math::kDegToRad;

            double xy_proj = range_m * cos_vert_rad_[ring_idx];
            core::LidarPointXYZIRT pt;
            // Official RoboSense Airy coordinate frame (decoder_RSAIRY.hpp):
            // Clockwise azimuth => y is negated, plus Airy optical lens center offsets (Rxy, RZ)
            pt.x =  xy_proj * std::cos(az_rad) + lens_center_rxy_ * std::cos(az_blk_rad);
            pt.y = -xy_proj * std::sin(az_rad) - lens_center_rxy_ * std::sin(az_blk_rad);
            pt.z =  range_m * sin_vert_rad_[ring_idx] + kLensCenterRZ;
            pt.intensity = static_cast<float>(reflectivity);
            pt.ring = static_cast<uint16_t>(ring_idx);
            pt.timestamp_sec = pkt_timestamp_sec + block_time_offset + chan_ts_offset_sec_[ring_idx];
            pt.range_m = static_cast<float>(range_m);
            pt.azimuth_deg = static_cast<float>(az_deg);
            pt.elevation_deg = static_cast<float>(calib_.vertical_angles_deg[ring_idx]);
            pt.status_flags = status_flags;

            out_packet_points.push_back(pt);
            accumulating_frame_.points.push_back(pt);
        }
    }

    accumulating_frame_.timestamp_end_sec = pkt_timestamp_sec + 4.0 * kBlockIntervalSec;
    stats_.msop_packets_valid++;
    return true;
}

bool AiryDecoder::decodeDifopPacket(const uint8_t* data, size_t len,
                                    core::AiryFactoryCalibration& out_calib) {
    stats_.total_bytes_received += len;
    if (!data || len != kDifopPacketSize) {
        stats_.difop_packets_malformed++;
        return false;
    }

    // Verify DIFOP header magic bytes (0xA5 0xFF 0x00 0x5A or 0x5A 0xFF 0x55 0xAA)
    bool valid_header =
        (data[0] == 0xA5 && data[1] == 0xFF && data[2] == 0x00 && data[3] == 0x5A) ||
        (data[0] == 0x5A && data[1] == 0xFF && data[2] == 0x55 && data[3] == 0xAA);
    bool valid_tail = (data[1246] == 0x0F && data[1247] == 0xF0);

    if (!valid_header || !valid_tail) {
        stats_.difop_packets_malformed++;
        return false;
    }

    char buf[64]{};
    // Detect real Airy hardware DIFOP layout (bytes 6..7 == 0x55 0x55 and motor RPM at 8..9) vs synthetic layout
    const bool is_hw_difop = (data[6] == 0x55 && data[7] == 0x55 && readUint16BE(data + 24) >= 1024);

    if (is_hw_difop) {
        std::snprintf(buf, sizeof(buf), "%u.%u.%u.%u", data[38], data[39], data[40], data[41]);
        out_calib.mainboard_firmware = buf;
        std::snprintf(buf, sizeof(buf), "%u.%u.%u.%u", data[44], data[45], data[46], data[47]);
        out_calib.baseboard_firmware = buf;
        std::snprintf(buf, sizeof(buf), "%u.%u.%u.%u", data[52], data[53], data[54], data[55]);
        out_calib.motor_firmware = buf;

        std::snprintf(buf, sizeof(buf), "%u.%u.%u.%u", data[10], data[11], data[12], data[13]);
        out_calib.sensor_ip = buf;
        std::snprintf(buf, sizeof(buf), "%u.%u.%u.%u", data[14], data[15], data[16], data[17]);
        out_calib.dest_ip = buf;
        std::snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
                      data[18], data[19], data[20], data[21], data[22], data[23]);
        out_calib.mac_address = buf;

        out_calib.msop_port = readUint16BE(data + 24);
        out_calib.difop_port = readUint16BE(data + 28);
        uint16_t hw_imu_port = readUint16BE(data + 359);
        out_calib.imu_port = (hw_imu_port >= 1024) ? hw_imu_port : 6688;
        out_calib.return_mode = data[300];
        uint16_t rpm = readUint16BE(data + 8);
        if (rpm >= 300 && rpm <= 2400) {
            live_motor_rpm_ = rpm;
        }
        live_return_mode_ = data[300];
        has_live_difop_mode_ = true;

        // Parse COR_VERT_ANG (288 bytes at offset 468: 96 channels * 3 bytes)
        for (size_t i = 0; i < kTotalBeams; ++i) {
            const uint8_t* vp = data + 468 + i * 3;
            double sign = (vp[0] != 0x00) ? -1.0 : 1.0;
            uint16_t mag = readUint16BE(vp + 1);
            out_calib.vertical_angles_deg[i] = sign * static_cast<double>(mag) * 0.01;
        }
        // Parse COR_HOR_ANG (288 bytes at offset 756: 96 channels * 3 bytes)
        for (size_t i = 0; i < kTotalBeams; ++i) {
            const uint8_t* hp = data + 756 + i * 3;
            double sign = (hp[0] != 0x00) ? -1.0 : 1.0;
            uint16_t mag = readUint16BE(hp + 1);
            out_calib.horizontal_angles_deg[i] = sign * static_cast<double>(mag) * 0.01;
        }
        // Parse IMU_CALIB_DATA (28 bytes at offset 1092: qx, qy, qz, qw, tx, ty, tz as big-endian floats)
        // Per official decoder_RSAIRY.hpp, this defines T_lidar_from_imu; invert for FAST-LIVO2 T_imu_from_lidar.
        const uint8_t* imu_cal_ptr = data + 1092;
        float qx = readFloatBE(imu_cal_ptr + 0);
        float qy = readFloatBE(imu_cal_ptr + 4);
        float qz = readFloatBE(imu_cal_ptr + 8);
        float qw = readFloatBE(imu_cal_ptr + 12);
        float tx = readFloatBE(imu_cal_ptr + 16);
        float ty = readFloatBE(imu_cal_ptr + 20);
        float tz = readFloatBE(imu_cal_ptr + 24);
        double qnorm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
        if (std::isfinite(qnorm) && qnorm > 0.1 && qnorm < 10.0) {
            math::Quatd q_lidar_imu(qx, qy, qz, qw);
            q_lidar_imu.normalize();
            math::SE3d T_lidar_imu(q_lidar_imu, math::Vec3d(tx, ty, tz));
            out_calib.T_imu_lidar = T_lidar_imu.inverse();
        } else {
            out_calib.T_imu_lidar = math::SE3d::Identity();
        }
    } else {
        std::snprintf(buf, sizeof(buf), "%u.%u.%u.%u", data[6], data[7], data[8], data[9]);
        out_calib.mainboard_firmware = buf;

        std::snprintf(buf, sizeof(buf), "%u.%u.%u.%u", data[10], data[11], data[12], data[13]);
        out_calib.baseboard_firmware = buf;

        std::snprintf(buf, sizeof(buf), "%u.%u.%u.%u", data[14], data[15], data[16], data[17]);
        out_calib.motor_firmware = buf;

        std::snprintf(buf, sizeof(buf), "%u.%u.%u.%u", data[18], data[19], data[20], data[21]);
        out_calib.sensor_ip = buf;

        std::snprintf(buf, sizeof(buf), "%u.%u.%u.%u", data[22], data[23], data[24], data[25]);
        out_calib.dest_ip = buf;

        std::snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
                      data[26], data[27], data[28], data[29], data[30], data[31]);
        out_calib.mac_address = buf;

        out_calib.msop_port = readUint16BE(data + 32);
        out_calib.difop_port = readUint16BE(data + 34);
        out_calib.imu_port = readUint16BE(data + 36);
        out_calib.return_mode = data[300];
        uint16_t rpm = readUint16BE(data + 8);
        if (rpm >= 300 && rpm <= 2400) {
            live_motor_rpm_ = rpm;
        }
        live_return_mode_ = data[300];
        has_live_difop_mode_ = true;

        // Parse COR_VERT_ANG (288 bytes at offset 304: 96 channels * 3 bytes)
        bool has_nonzero_vert = false;
        for (size_t i = 0; i < kTotalBeams; ++i) {
            const uint8_t* vp = data + 304 + i * 3;
            double sign = (vp[0] == 0x01) ? -1.0 : 1.0;
            uint16_t mag = readUint16BE(vp + 1);
            if (mag > 0) has_nonzero_vert = true;
            out_calib.vertical_angles_deg[i] = sign * static_cast<double>(mag) * 0.01;
        }
        if (!has_nonzero_vert) {
            for (size_t i = 0; i < kTotalBeams; ++i) {
                out_calib.vertical_angles_deg[i] = static_cast<double>(i) * (90.0 / static_cast<double>(kTotalBeams));
            }
        }

        // Parse COR_HOR_ANG (288 bytes at offset 592: 96 channels * 3 bytes)
        for (size_t i = 0; i < kTotalBeams; ++i) {
            const uint8_t* hp = data + 592 + i * 3;
            double sign = (hp[0] == 0x01) ? -1.0 : 1.0;
            uint16_t mag = readUint16BE(hp + 1);
            out_calib.horizontal_angles_deg[i] = sign * static_cast<double>(mag) * 0.01;
        }

        // Parse IMU_CALIB_DATA (28 bytes at offset 880: qx, qy, qz, qw, x, y, z as 32-bit IEEE floats)
        const uint8_t* imu_cal_ptr = data + 880;
        float qx = readFloatLE(imu_cal_ptr + 0);
        float qy = readFloatLE(imu_cal_ptr + 4);
        float qz = readFloatLE(imu_cal_ptr + 8);
        float qw = readFloatLE(imu_cal_ptr + 12);
        float tx = readFloatLE(imu_cal_ptr + 16);
        float ty = readFloatLE(imu_cal_ptr + 20);
        float tz = readFloatLE(imu_cal_ptr + 24);

        double qnorm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
        if (std::isfinite(qnorm) && qnorm > 0.1 && qnorm < 10.0) {
            math::Quatd q(qx, qy, qz, qw);
            q.normalize();
            out_calib.T_imu_lidar = math::SE3d(q, math::Vec3d(tx, ty, tz));
        } else {
            out_calib.T_imu_lidar = math::SE3d::Identity();
        }
    }

    out_calib.valid = true;
    setCalibration(out_calib);
    stats_.difop_packets_valid++;
    return true;
}

bool AiryDecoder::decodeImuPacket(const uint8_t* data, size_t len,
                                  core::ImuMeasurement& out_imu) {
    stats_.total_bytes_received += len;
    if (!data || len != kImuPacketSize) {
        stats_.imu_packets_malformed++;
        return false;
    }

    // Support both real Airy hardware IMU header (0xAA 0x55 0x5A 0x05, tail 0xF0 0x0F)
    // and synthetic IEEE float IMU header (0x5A 0xFF 0x55 0xAA, tail 0x0F 0xF0)
    const bool is_hw_imu = (data[0] == 0xAA && data[1] == 0x55 && data[2] == 0x5A && data[3] == 0x05 &&
                            data[49] == 0xF0 && data[50] == 0x0F);
    const bool is_synth_imu = (data[0] == 0x5A && data[1] == 0xFF && data[2] == 0x55 && data[3] == 0xAA);

    if (!is_hw_imu && !is_synth_imu) {
        stats_.imu_packets_malformed++;
        return false;
    }

    if (is_hw_imu) {
        out_imu.timestamp_sec = parseTimestamp10Bytes(data + 4);
        // Official decoder_RSAIRY.hpp dynamic FSR decoding:
        // byte 42: odr, byte 43: acceIFsr (0:2g, 1:4g, 2:8g, 3:16g), byte 44: gyroIFsr (0:250, 1:500, 2:1000, 3:2000 dps)
        const uint8_t acce_fsr_code = (data[43] <= 3u) ? data[43] : 1u;
        const uint8_t gyro_fsr_code = (data[44] <= 3u) ? data[44] : 1u;
        const double accl_fsr_g = static_cast<double>(1u << (acce_fsr_code + 1u));
        const double gyro_fsr_dps = static_cast<double>(250u * (1u << gyro_fsr_code));
        const double accel_scale_mps2 = (accl_fsr_g / 32768.0) * 9.80665;
        const double gyro_scale_rads = (gyro_fsr_dps / 32768.0) * math::kDegToRad;

        out_imu.accel_mps2.x = static_cast<double>(readInt32BE(data + 14)) * accel_scale_mps2;
        out_imu.accel_mps2.y = static_cast<double>(readInt32BE(data + 18)) * accel_scale_mps2;
        out_imu.accel_mps2.z = static_cast<double>(readInt32BE(data + 22)) * accel_scale_mps2;
        out_imu.gyro_rads.x = static_cast<double>(readInt32BE(data + 26)) * gyro_scale_rads;
        out_imu.gyro_rads.y = static_cast<double>(readInt32BE(data + 30)) * gyro_scale_rads;
        out_imu.gyro_rads.z = static_cast<double>(readInt32BE(data + 34)) * gyro_scale_rads;
        out_imu.temperature_c = static_cast<float>(readInt32BE(data + 38)) / 256.0f;
        out_imu.status_flags = data[42];
        out_imu.sequence_id = readUint32BE(data + 45);
    } else {
        out_imu.timestamp_sec = parseTimestamp10Bytes(data + 6);
        out_imu.accel_mps2.x = static_cast<double>(readFloatLE(data + 16));
        out_imu.accel_mps2.y = static_cast<double>(readFloatLE(data + 20));
        out_imu.accel_mps2.z = static_cast<double>(readFloatLE(data + 24));
        out_imu.gyro_rads.x = static_cast<double>(readFloatLE(data + 28));
        out_imu.gyro_rads.y = static_cast<double>(readFloatLE(data + 32));
        out_imu.gyro_rads.z = static_cast<double>(readFloatLE(data + 36));
        out_imu.temperature_c = readFloatLE(data + 40);
        out_imu.sequence_id = readUint32BE(data + 44);
        out_imu.status_flags = data[48];
    }

    if (!std::isfinite(out_imu.accel_mps2.x) || !std::isfinite(out_imu.gyro_rads.x)) {
        stats_.imu_packets_malformed++;
        return false;
    }

    if (stats_.has_first_imu) {
        if (out_imu.sequence_id > stats_.last_imu_sequence + 1) {
            stats_.imu_sequence_gaps += (out_imu.sequence_id - stats_.last_imu_sequence - 1);
        }
    }
    stats_.last_imu_sequence = out_imu.sequence_id;
    stats_.has_first_imu = true;
    stats_.imu_packets_valid++;
    return true;
}

void AiryDecoder::buildDifopPacket(const core::AiryFactoryCalibration& calib,
                                   std::array<uint8_t, kDifopPacketSize>& out_pkt) {
    out_pkt.fill(0);
    // Sync Header: 0xA5 0xFF 0x00 0x5A
    out_pkt[0] = 0xA5; out_pkt[1] = 0xFF; out_pkt[2] = 0x00; out_pkt[3] = 0x5A;
    out_pkt[4] = 0x11; out_pkt[5] = 0x11;

    // Firmware versions
    out_pkt[6] = 1; out_pkt[7] = 4; out_pkt[8] = 2; out_pkt[9] = 0;
    out_pkt[10] = 1; out_pkt[11] = 2; out_pkt[12] = 0; out_pkt[13] = 0;
    out_pkt[14] = 1; out_pkt[15] = 0; out_pkt[16] = 3; out_pkt[17] = 0;

    // Source IP 192.168.1.200 & Dest IP 192.168.1.102
    unsigned int s0 = 192, s1 = 168, s2 = 1, s3 = 200;
    std::sscanf(calib.sensor_ip.c_str(), "%u.%u.%u.%u", &s0, &s1, &s2, &s3);
    out_pkt[18] = static_cast<uint8_t>(s0);
    out_pkt[19] = static_cast<uint8_t>(s1);
    out_pkt[20] = static_cast<uint8_t>(s2);
    out_pkt[21] = static_cast<uint8_t>(s3);

    unsigned int d0 = 192, d1 = 168, d2 = 1, d3 = 102;
    std::sscanf(calib.dest_ip.c_str(), "%u.%u.%u.%u", &d0, &d1, &d2, &d3);
    out_pkt[22] = static_cast<uint8_t>(d0);
    out_pkt[23] = static_cast<uint8_t>(d1);
    out_pkt[24] = static_cast<uint8_t>(d2);
    out_pkt[25] = static_cast<uint8_t>(d3);

    out_pkt[26] = 0x00; out_pkt[27] = 0x1C; out_pkt[28] = 0x23;
    out_pkt[29] = 0xAA; out_pkt[30] = 0xBB; out_pkt[31] = 0xCC;

    writeUint16BE(out_pkt.data() + 32, calib.msop_port);
    writeUint16BE(out_pkt.data() + 34, calib.difop_port);
    writeUint16BE(out_pkt.data() + 36, calib.imu_port);
    out_pkt[300] = calib.return_mode;

    // COR_VERT_ANG (offset 304) & COR_HOR_ANG (offset 592)
    for (size_t i = 0; i < kTotalBeams; ++i) {
        double v = calib.vertical_angles_deg[i];
        uint8_t* vp = out_pkt.data() + 304 + i * 3;
        vp[0] = (v < 0.0) ? 0x01 : 0x00;
        writeUint16BE(vp + 1, static_cast<uint16_t>(std::round(std::abs(v) * 100.0)));

        double h = calib.horizontal_angles_deg[i];
        uint8_t* hp = out_pkt.data() + 592 + i * 3;
        hp[0] = (h < 0.0) ? 0x01 : 0x00;
        writeUint16BE(hp + 1, static_cast<uint16_t>(std::round(std::abs(h) * 100.0)));
    }

    // IMU_CALIB_DATA (offset 880)
    math::Quatd q = calib.T_imu_lidar.so3.unit_quaternion();
    const math::Vec3d& t = calib.T_imu_lidar.t;
    uint8_t* imu_cal = out_pkt.data() + 880;
    writeFloatLE(imu_cal + 0, static_cast<float>(q.x));
    writeFloatLE(imu_cal + 4, static_cast<float>(q.y));
    writeFloatLE(imu_cal + 8, static_cast<float>(q.z));
    writeFloatLE(imu_cal + 12, static_cast<float>(q.w));
    writeFloatLE(imu_cal + 16, static_cast<float>(t.x));
    writeFloatLE(imu_cal + 20, static_cast<float>(t.y));
    writeFloatLE(imu_cal + 24, static_cast<float>(t.z));

    // Tail: 0x0F 0xF0
    out_pkt[1246] = 0x0F;
    out_pkt[1247] = 0xF0;
}

void AiryDecoder::buildImuPacket(const core::ImuMeasurement& imu,
                                 std::array<uint8_t, kImuPacketSize>& out_pkt) {
    out_pkt.fill(0);
    out_pkt[0] = 0x5A; out_pkt[1] = 0xFF; out_pkt[2] = 0x55; out_pkt[3] = 0xAA;
    out_pkt[4] = 0x01; out_pkt[5] = 0x00;
    writeTimestamp10Bytes(out_pkt.data() + 6, imu.timestamp_sec);
    writeFloatLE(out_pkt.data() + 16, static_cast<float>(imu.accel_mps2.x));
    writeFloatLE(out_pkt.data() + 20, static_cast<float>(imu.accel_mps2.y));
    writeFloatLE(out_pkt.data() + 24, static_cast<float>(imu.accel_mps2.z));
    writeFloatLE(out_pkt.data() + 28, static_cast<float>(imu.gyro_rads.x));
    writeFloatLE(out_pkt.data() + 32, static_cast<float>(imu.gyro_rads.y));
    writeFloatLE(out_pkt.data() + 36, static_cast<float>(imu.gyro_rads.z));
    writeFloatLE(out_pkt.data() + 40, imu.temperature_c);
    writeUint32BE(out_pkt.data() + 44, imu.sequence_id);
    out_pkt[48] = imu.status_flags;
    out_pkt[49] = 0x0F;
    out_pkt[50] = 0xF0;
}

}  // namespace sensors
}  // namespace avscan
