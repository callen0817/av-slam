#pragma once

#include "avscan/core/Types.hpp"
#include "avscan/math/SophusLie.hpp"
#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

namespace avscan {
namespace sensors {

enum class GnssFixQuality : uint8_t {
    INVALID = 0,
    GPS_SINGLE = 1,    // ~2.5 m sigma
    DGPS = 2,          // ~1.0 m sigma
    RTK_FIXED = 4,     // ~0.02 m sigma (cm-grade)
    RTK_FLOAT = 5      // ~0.30 m sigma
};

struct GnssRtkMeasurement {
    double timestamp_sec{0.0};
    double latitude_deg{0.0};
    double longitude_deg{0.0};
    double altitude_m{0.0};
    GnssFixQuality fix_quality{GnssFixQuality::INVALID};
    int satellites_used{0};
    double hdop{99.0};
    // Local ENU coordinates relative to first valid fix origin
    math::Vec3d enu_position_m{0.0, 0.0, 0.0};
    double horizontal_sigma_m{10.0};
    double vertical_sigma_m{20.0};
    // Optional dual-antenna true heading ($GPHDT / $GNHDT, degrees clockwise from True North)
    double heading_deg{0.0};
    double heading_sigma_deg{2.0};
    bool has_dual_antenna_heading{false};
    // Multi-receiver metadata (e.g. "uins3_rtk", "imx5_rtk", "ios_gps") and parent rig binding
    std::string source_id{};
    std::string parent_rig_id{"primary"};
    bool valid{false};
};

// NMEA-0183 ($GPGGA / $GNGGA / $GPHDT / $GNHDT) parser & WGS-84 LLA -> Local ENU tangent plane projector
class GnssRtkProcessor {
public:
    GnssRtkProcessor() = default;

    void reset();
    bool hasOrigin() const { return has_origin_; }

    // Parse an NMEA GGA sentence (e.g. from Inertial Sense uINS-3/IMX-5, u-blox ZED-F9P, Emlid Reach)
    bool parseNmeaGga(const std::string& sentence, double timestamp_sec, GnssRtkMeasurement& out_fix);

    // Parse an NMEA HDT dual-antenna true heading sentence ($GPHDT / $GNHDT / $INHDT)
    static bool parseNmeaHdt(const std::string& sentence, double& out_heading_deg);

    // Project a raw WGS-84 fix into the local ENU frame (sets origin on first valid fix)
    bool projectToLocalEnu(GnssRtkMeasurement& io_fix);

    static void sigmasForFixQuality(GnssFixQuality q, double hdop,
                                    double& out_horiz_sigma_m, double& out_vert_sigma_m);

private:
    bool has_origin_{false};
    double origin_lat_rad_{0.0};
    double origin_lon_rad_{0.0};
    double origin_alt_m_{0.0};
};

// Cross-platform (iOS / iPadOS / Windows / Linux / Jetson) Ethernet/Wi-Fi UDP or TCP receiver
// for Inertial Sense uINS-3 / IMX-5 (via serial-to-Ethernet bridge, Jetson, or ScanAR compute box)
// and generic NMEA RTK streams ($PIMU, $PPIMU, $GNGGA, $GPGGA, $GPHDT, $GNHDT).
class NetworkInertialSenseReceiver {
public:
    using ImuCallback = std::function<void(const core::ImuMeasurement&)>;
    using NmeaCallback = std::function<void(const std::string& sentence)>;
    using HeadingCallback = std::function<void(double heading_deg)>;

    NetworkInertialSenseReceiver() = default;
    ~NetworkInertialSenseReceiver();

    NetworkInertialSenseReceiver(const NetworkInertialSenseReceiver&) = delete;
    NetworkInertialSenseReceiver& operator=(const NetworkInertialSenseReceiver&) = delete;

    void setCallbacks(ImuCallback on_imu, NmeaCallback on_gga, HeadingCallback on_hdt = nullptr);

    // Start UDP listener on `port` (if `tcp_host` is empty) or TCP client connecting to `tcp_host:port`
    bool start(uint16_t port, const std::string& tcp_host = "");
    void stop();

    bool isRunning() const { return running_.load(); }
    uint64_t imuSamplesDelivered() const { return imu_samples_.load(); }
    uint64_t ggaSentencesDelivered() const { return gga_sentences_.load(); }
    uint64_t hdtSentencesDelivered() const { return hdt_sentences_.load(); }
    std::string statusSummary() const;

    // Parse one ASCII line ($PIMU / $PPIMU / $GNGGA / $GPGGA / $GPHDT / $GNHDT) — exposed for unit tests
    void processAsciiLine(const std::string& raw_line, double timestamp_sec);

private:
    void receiveLoop(uint16_t port, std::string tcp_host);

    mutable std::mutex mutex_;
    ImuCallback on_imu_;
    NmeaCallback on_gga_;
    HeadingCallback on_hdt_;
    std::string status_summary_{"IDLE"};

    std::atomic<bool> running_{false};
    std::atomic<uint64_t> imu_samples_{0};
    std::atomic<uint64_t> gga_sentences_{0};
    std::atomic<uint64_t> hdt_sentences_{0};
    std::thread worker_;
};

}  // namespace sensors
}  // namespace avscan
