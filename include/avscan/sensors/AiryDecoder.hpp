#pragma once

#include "avscan/core/Types.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace avscan {
namespace sensors {

struct AiryPacketStats {
    uint64_t msop_packets_valid{0};
    uint64_t msop_packets_malformed{0};
    uint64_t msop_sequence_gaps{0};
    uint64_t msop_out_of_order{0};
    uint64_t difop_packets_valid{0};
    uint64_t difop_packets_malformed{0};
    uint64_t imu_packets_valid{0};
    uint64_t imu_packets_malformed{0};
    uint64_t imu_sequence_gaps{0};
    uint64_t total_bytes_received{0};
    uint32_t last_msop_sequence{0};
    uint32_t last_imu_sequence{0};
    bool has_first_msop{false};
    bool has_first_imu{false};

    double msopPacketLossRatio() const {
        uint64_t total_expected = msop_packets_valid + msop_sequence_gaps;
        return (total_expected > 0) ? (static_cast<double>(msop_sequence_gaps) / static_cast<double>(total_expected)) : 0.0;
    }
};

enum class AiryEnvironmentMode : uint8_t {
    INDOOR_SURVEY = 0,     // 10 Hz (600 RPM) + Strongest Return (max indoor geometric accuracy)
    OUTDOOR_FOLIAGE = 1,   // 10 Hz (600 RPM) + Dual Return (1.72M pts/s, penetrates trees/fences)
    DRONE_HIGH_SPEED = 2   // 20 Hz (1200 RPM) + Strongest Return (2x sweep rate, low motion blur)
};

class AiryDecoder {
public:
    static constexpr size_t kMsopPacketSize = 1248;
    static constexpr size_t kDifopPacketSize = 1248;
    static constexpr size_t kImuPacketSize = 51;

    static constexpr size_t kMsopHeaderSize = 42;
    static constexpr size_t kMsopBlocksPerPacket = 8;
    static constexpr size_t kMsopBlockSize = 148;
    static constexpr size_t kChannelsPerBlock = 48;
    static constexpr size_t kTotalBeams = 96;

    static constexpr double kDistanceResolutionMeters = 0.005;  // 5 mm per LSB (lower 14 bits)
    static constexpr double kAzimuthResolutionDeg = 0.01;       // 0.01 deg per LSB
    static constexpr double kBlockIntervalSec = 111.080e-6;     // 111.08 us per 96-beam firing pair (decoder_RSAIRY.hpp)
    static constexpr double kChannelIntervalSec = 1.157e-6;     // Nominal channel spacing
    static constexpr double kLensCenterRX = 0.0075;             // Airy optical lens center X offset (m)
    static constexpr double kLensCenterRY = 0.00664;            // Airy optical lens center Y offset (m)
    static constexpr double kLensCenterRZ = 0.04532;            // Airy optical lens center Z offset (m)
    static constexpr double kMinValidRangeMeters = 0.60;        // Blind zone matching av-scanar robosense.yaml (filters hand/rig hits)
    static constexpr double kMaxValidRangeMeters = 60.0;

    AiryDecoder();

    // Sets or updates calibration lookup tables (from DIFOP or default hemispherical 0..90 deg profile)
    void setCalibration(const core::AiryFactoryCalibration& calib);
    const core::AiryFactoryCalibration& getCalibration() const { return calib_; }

    // Decodes a 1248-byte MSOP UDP packet and appends valid 3D points to current sweep or emits a completed 360-deg frame
    bool decodeMsopPacket(const uint8_t* data, size_t len,
                          std::vector<core::LidarPointXYZIRT>& out_packet_points,
                          bool& out_sweep_completed,
                          core::LidarFrame& out_completed_frame);

    // Decodes a 1248-byte DIFOP UDP packet into AiryFactoryCalibration and updates internal angle lookup tables
    bool decodeDifopPacket(const uint8_t* data, size_t len,
                           core::AiryFactoryCalibration& out_calib);

    // Decodes a 51-byte IMU UDP packet into ImuMeasurement
    bool decodeImuPacket(const uint8_t* data, size_t len,
                         core::ImuMeasurement& out_imu);

    const AiryPacketStats& getStats() const { return stats_; }
    void resetStats() { stats_ = AiryPacketStats{}; }

    void setEnvironmentMode(AiryEnvironmentMode mode);
    AiryEnvironmentMode environmentMode() const { return env_mode_; }
    uint16_t liveMotorRpm() const { return live_motor_rpm_; }
    uint8_t liveReturnMode() const { return live_return_mode_; }
    std::string liveModeSummary() const;

    // Builds a 1248-byte RoboSense UCWP UDP configuration packet from a live DIFOP snapshot
    static bool buildUcwpFromDifop(const std::array<uint8_t, kDifopPacketSize>& base_difop,
                                   uint16_t motor_rpm,
                                   uint8_t return_mode,
                                   std::array<uint8_t, kDifopPacketSize>& out_ucwp);

    // Deterministic packet builders for protocol verification & recorded dataset synthesis
    static void buildDifopPacket(const core::AiryFactoryCalibration& calib,
                                 std::array<uint8_t, kDifopPacketSize>& out_pkt);

    static void buildImuPacket(const core::ImuMeasurement& imu,
                               std::array<uint8_t, kImuPacketSize>& out_pkt);

private:
    void rebuildTrigonometricTables();

    core::AiryFactoryCalibration calib_{};
    AiryPacketStats stats_{};

    std::array<double, kTotalBeams> cos_vert_rad_{};
    std::array<double, kTotalBeams> sin_vert_rad_{};
    std::array<double, kTotalBeams> hor_offset_deg_{};
    std::array<double, kTotalBeams> chan_ts_offset_sec_{};
    std::array<double, kTotalBeams> chan_az_ratio_{};
    double lens_center_rxy_{0.010017};

    double last_azimuth_deg_{-1.0};
    uint64_t next_frame_id_{1};
    uint32_t packets_in_current_sweep_{0};
    core::LidarFrame accumulating_frame_{};

    AiryEnvironmentMode env_mode_{AiryEnvironmentMode::INDOOR_SURVEY};
    double active_min_range_m_{kMinValidRangeMeters};
    double active_max_range_m_{60.0};
    uint16_t live_motor_rpm_{600};
    uint8_t live_return_mode_{0x04};
    bool has_live_difop_mode_{false};
};

}  // namespace sensors
}  // namespace avscan
