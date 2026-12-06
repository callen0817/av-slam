#include "avscan/sensors/GnssRtkReceiver.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <sstream>
#include <vector>

#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace avscan {
namespace sensors {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kWgs84A = 6378137.0;
constexpr double kWgs84E2 = 6.69437999014e-3;

double nowSteadySeconds() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

bool parseDoubleSafe(const std::string& s, double& out) {
    if (s.empty()) return false;
    try {
        out = std::stod(s);
        return std::isfinite(out);
    } catch (...) {
        return false;
    }
}

std::vector<std::string> splitCsvTokens(const std::string& s) {
    std::vector<std::string> out;
    std::stringstream ss(s);
    std::string tok;
    while (std::getline(ss, tok, ',')) {
        out.push_back(tok);
    }
    return out;
}

double nmeaCoordToDeg(const std::string& raw, const std::string& hemi) {
    if (raw.empty()) return 0.0;
    double val = 0.0;
    if (!parseDoubleSafe(raw, val)) return 0.0;
    int deg = static_cast<int>(std::floor(val / 100.0));
    double mins = val - deg * 100.0;
    double out = static_cast<double>(deg) + mins / 60.0;
    if (hemi == "S" || hemi == "W") out = -out;
    return out;
}

}  // namespace

void GnssRtkProcessor::reset() {
    has_origin_ = false;
    origin_lat_rad_ = 0.0;
    origin_lon_rad_ = 0.0;
    origin_alt_m_ = 0.0;
}

void GnssRtkProcessor::sigmasForFixQuality(GnssFixQuality q, double hdop,
                                           double& out_horiz_sigma_m, double& out_vert_sigma_m) {
    double hd = std::clamp(hdop, 0.5, 10.0);
    switch (q) {
        case GnssFixQuality::RTK_FIXED:
            out_horiz_sigma_m = 0.02 * hd;
            out_vert_sigma_m  = 0.04 * hd;
            break;
        case GnssFixQuality::RTK_FLOAT:
            out_horiz_sigma_m = 0.30 * hd;
            out_vert_sigma_m  = 0.50 * hd;
            break;
        case GnssFixQuality::DGPS:
            out_horiz_sigma_m = 1.00 * hd;
            out_vert_sigma_m  = 1.80 * hd;
            break;
        case GnssFixQuality::GPS_SINGLE:
            out_horiz_sigma_m = 2.50 * hd;
            out_vert_sigma_m  = 4.50 * hd;
            break;
        default:
            out_horiz_sigma_m = 50.0;
            out_vert_sigma_m  = 100.0;
            break;
    }
}

bool GnssRtkProcessor::projectToLocalEnu(GnssRtkMeasurement& io_fix) {
    if (io_fix.fix_quality == GnssFixQuality::INVALID) {
        io_fix.valid = false;
        return false;
    }

    const double lat_rad = io_fix.latitude_deg * kDegToRad;
    const double lon_rad = io_fix.longitude_deg * kDegToRad;
    if (!has_origin_) {
        origin_lat_rad_ = lat_rad;
        origin_lon_rad_ = lon_rad;
        origin_alt_m_ = io_fix.altitude_m;
        has_origin_ = true;
    }

    const double sin_lat = std::sin(origin_lat_rad_);
    const double cos_lat = std::cos(origin_lat_rad_);
    const double N = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sin_lat * sin_lat);
    const double M = kWgs84A * (1.0 - kWgs84E2) / std::pow(1.0 - kWgs84E2 * sin_lat * sin_lat, 1.5);

    const double dlat = lat_rad - origin_lat_rad_;
    const double dlon = lon_rad - origin_lon_rad_;

    io_fix.enu_position_m.x = (N + origin_alt_m_) * cos_lat * dlon;  // East
    io_fix.enu_position_m.y = (M + origin_alt_m_) * dlat;            // North
    io_fix.enu_position_m.z = io_fix.altitude_m - origin_alt_m_;     // Up
    sigmasForFixQuality(io_fix.fix_quality, io_fix.hdop,
                        io_fix.horizontal_sigma_m, io_fix.vertical_sigma_m);
    io_fix.valid = true;
    return true;
}

bool GnssRtkProcessor::parseNmeaGga(const std::string& sentence,
                                    double timestamp_sec,
                                    GnssRtkMeasurement& out_fix) {
    out_fix = GnssRtkMeasurement{};
    if (sentence.size() < 15) return false;
    if (sentence.find("GGA") == std::string::npos) return false;

    std::string body = sentence;
    auto star = body.find('*');
    if (star != std::string::npos) body = body.substr(0, star);

    std::vector<std::string> fields;
    std::stringstream ss(body);
    std::string tok;
    while (std::getline(ss, tok, ',')) {
        fields.push_back(tok);
    }
    if (fields.size() < 10) return false;
    if (fields[2].empty() || fields[4].empty() || fields[6].empty()) return false;

    int qual_int = std::stoi(fields[6]);
    if (qual_int <= 0) return false;

    out_fix.timestamp_sec = timestamp_sec;
    out_fix.latitude_deg = nmeaCoordToDeg(fields[2], fields[3]);
    out_fix.longitude_deg = nmeaCoordToDeg(fields[4], fields[5]);
    out_fix.fix_quality = static_cast<GnssFixQuality>(qual_int);
    out_fix.satellites_used = fields[7].empty() ? 0 : std::stoi(fields[7]);
    out_fix.hdop = fields[8].empty() ? 1.5 : std::stod(fields[8]);
    out_fix.altitude_m = fields[9].empty() ? 0.0 : std::stod(fields[9]);
    return projectToLocalEnu(out_fix);
}

bool GnssRtkProcessor::parseNmeaHdt(const std::string& sentence, double& out_heading_deg) {
    if (sentence.size() < 8) return false;
    if (sentence.find("HDT,") == std::string::npos) return false;
    std::string body = sentence;
    auto star = body.find('*');
    if (star != std::string::npos) body = body.substr(0, star);
    auto fields = splitCsvTokens(body);
    if (fields.size() < 2 || fields[1].empty()) return false;
    double hdg = 0.0;
    if (!parseDoubleSafe(fields[1], hdg)) return false;
    if (hdg < -360.0 || hdg > 720.0) return false;
    while (hdg < 0.0) hdg += 360.0;
    while (hdg >= 360.0) hdg -= 360.0;
    out_heading_deg = hdg;
    return true;
}

NetworkInertialSenseReceiver::~NetworkInertialSenseReceiver() {
    stop();
}

void NetworkInertialSenseReceiver::setCallbacks(ImuCallback on_imu, NmeaCallback on_gga, HeadingCallback on_hdt) {
    std::lock_guard<std::mutex> lk(mutex_);
    on_imu_ = std::move(on_imu);
    on_gga_ = std::move(on_gga);
    on_hdt_ = std::move(on_hdt);
}

std::string NetworkInertialSenseReceiver::statusSummary() const {
    std::lock_guard<std::mutex> lk(mutex_);
    return status_summary_;
}

bool NetworkInertialSenseReceiver::start(uint16_t port, const std::string& tcp_host) {
    if (port == 0) return false;
    stop();
    imu_samples_.store(0);
    gga_sentences_.store(0);
    hdt_sentences_.store(0);
    running_.store(true);
    worker_ = std::thread(&NetworkInertialSenseReceiver::receiveLoop, this, port, tcp_host);
    return true;
}

void NetworkInertialSenseReceiver::stop() {
    running_.store(false);
    if (worker_.joinable()) {
        worker_.join();
    }
    std::lock_guard<std::mutex> lk(mutex_);
    status_summary_ = "IDLE";
}

void NetworkInertialSenseReceiver::processAsciiLine(const std::string& raw_line, double timestamp_sec) {
    if (raw_line.size() < 6 || raw_line[0] != '$') return;
    std::string line = raw_line;
    auto star = line.find('*');
    if (star != std::string::npos) line = line.substr(0, star);

    // 1. NMEA GGA RTK position ($GNGGA / $GPGGA)
    if (line.rfind("$GNGGA,", 0) == 0 || line.rfind("$GPGGA,", 0) == 0) {
        gga_sentences_.fetch_add(1);
        NmeaCallback cb;
        {
            std::lock_guard<std::mutex> lk(mutex_);
            cb = on_gga_;
        }
        if (cb) cb(raw_line);
        return;
    }

    // 2. Dual-Antenna True Heading ($GPHDT / $GNHDT / $INHDT)
    double hdg_deg = 0.0;
    if (GnssRtkProcessor::parseNmeaHdt(raw_line, hdg_deg)) {
        hdt_sentences_.fetch_add(1);
        HeadingCallback hcb;
        {
            std::lock_guard<std::mutex> lk(mutex_);
            hcb = on_hdt_;
        }
        if (hcb) hcb(hdg_deg);
        return;
    }

    // 3. Inertial Sense Processed / Pre-integrated IMU ($PIMU / $PPIMU, NED -> AV-SLAM FLU)
    if (line.rfind("$PIMU,", 0) == 0 || line.rfind("$PPIMU,", 0) == 0) {
        const bool is_preint = (line.rfind("$PPIMU,", 0) == 0);
        auto fields = splitCsvTokens(line);
        if (fields.size() < 8) return;
        double gx = 0.0, gy = 0.0, gz = 0.0;
        double ax = 0.0, ay = 0.0, az = 0.0;
        if (!parseDoubleSafe(fields[2], gx) || !parseDoubleSafe(fields[3], gy) || !parseDoubleSafe(fields[4], gz) ||
            !parseDoubleSafe(fields[5], ax) || !parseDoubleSafe(fields[6], ay) || !parseDoubleSafe(fields[7], az)) {
            return;
        }
        if (is_preint && fields.size() >= 9) {
            double dt = 0.005;
            if (parseDoubleSafe(fields[8], dt) && dt > 1e-5) {
                gx /= dt; gy /= dt; gz /= dt;
                ax /= dt; ay /= dt; az /= dt;
            }
        }
        core::ImuMeasurement meas;
        meas.timestamp_sec = (timestamp_sec > 0.0) ? timestamp_sec : nowSteadySeconds();
        meas.gyro_rads  = math::Vec3d(gx, -gy, -gz);
        meas.accel_mps2 = math::Vec3d(ax, -ay, -az);
        imu_samples_.fetch_add(1);
        ImuCallback icb;
        {
            std::lock_guard<std::mutex> lk(mutex_);
            icb = on_imu_;
        }
        if (icb) icb(meas);
    }
}

void NetworkInertialSenseReceiver::receiveLoop(uint16_t port, std::string tcp_host) {
#if defined(_WIN32)
    using SockT = SOCKET;
    static constexpr SockT kBadSock = INVALID_SOCKET;
    WSADATA wsa{};
    WSAStartup(MAKEWORD(2, 2), &wsa);
    auto closeSock = [](SockT s) { if (s != INVALID_SOCKET) closesocket(s); };
#else
    using SockT = int;
    static constexpr SockT kBadSock = -1;
    auto closeSock = [](SockT s) { if (s >= 0) close(s); };
#endif

    const bool use_tcp = !tcp_host.empty();
    SockT sock = kBadSock;
    std::string accum;
    char buf[2048]{};

    auto openConnection = [&]() -> bool {
        closeSock(sock);
        sock = kBadSock;
        if (!use_tcp) {
            sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
            if (sock == kBadSock) return false;
            int reuse = 1;
            setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));
            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = htonl(INADDR_ANY);
            addr.sin_port = htons(port);
            if (bind(sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
                closeSock(sock);
                sock = kBadSock;
                return false;
            }
            std::lock_guard<std::mutex> lk(mutex_);
            status_summary_ = "UDP :" + std::to_string(port) + " LISTENING";
            return true;
        } else {
            sock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
            if (sock == kBadSock) return false;
            sockaddr_in dst{};
            dst.sin_family = AF_INET;
            dst.sin_port = htons(port);
            if (inet_pton(AF_INET, tcp_host.c_str(), &dst.sin_addr) != 1) {
                closeSock(sock);
                sock = kBadSock;
                return false;
            }
            if (connect(sock, reinterpret_cast<sockaddr*>(&dst), sizeof(dst)) != 0) {
                closeSock(sock);
                sock = kBadSock;
                return false;
            }
            std::lock_guard<std::mutex> lk(mutex_);
            status_summary_ = "TCP " + tcp_host + ":" + std::to_string(port) + " CONNECTED";
            return true;
        }
    };

    while (running_.load()) {
        if (sock == kBadSock) {
            if (!openConnection()) {
                {
                    std::lock_guard<std::mutex> lk(mutex_);
                    status_summary_ = use_tcp
                        ? ("TCP WAITING " + tcp_host + ":" + std::to_string(port))
                        : ("UDP BIND RETRY :" + std::to_string(port));
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                continue;
            }
        }

        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(sock, &rfds);
        timeval tv{};
        tv.tv_sec = 0;
        tv.tv_usec = 50000;  // 50 ms
        int ready = select(static_cast<int>(sock + 1), &rfds, nullptr, nullptr, &tv);
        if (ready <= 0) continue;

        int n = 0;
        if (!use_tcp) {
            sockaddr_in src{};
            socklen_t slen = sizeof(src);
            n = static_cast<int>(recvfrom(sock, buf, sizeof(buf) - 1, 0,
                                          reinterpret_cast<sockaddr*>(&src), &slen));
        } else {
            n = static_cast<int>(recv(sock, buf, sizeof(buf) - 1, 0));
            if (n <= 0) {
                closeSock(sock);
                sock = kBadSock;
                accum.clear();
                continue;
            }
        }

        if (n > 0) {
            const double ts = nowSteadySeconds();
            accum.append(buf, static_cast<size_t>(n));
            size_t pos = 0;
            while ((pos = accum.find('\n')) != std::string::npos) {
                std::string line = accum.substr(0, pos);
                accum.erase(0, pos + 1);
                if (!line.empty() && line.back() == '\r') line.pop_back();
                processAsciiLine(line, ts);
            }
            if (accum.size() > 8192) accum.clear();
        }
    }

    closeSock(sock);
#if defined(_WIN32)
    WSACleanup();
#endif
}

}  // namespace sensors
}  // namespace avscan
