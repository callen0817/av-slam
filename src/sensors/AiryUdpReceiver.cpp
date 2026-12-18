#include "avscan/sensors/AiryUdpReceiver.hpp"
#include <algorithm>
#include <chrono>
#include <cstring>

#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace avscan {
namespace sensors {

RawSensorRecorder::~RawSensorRecorder() {
    close();
}

uint32_t RawSensorRecorder::computeCrc32(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (int b = 0; b < 8; ++b) {
            uint32_t mask = -(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

bool RawSensorRecorder::openForWrite(const std::string& file_path) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (out_stream_.is_open()) {
        out_stream_.close();
    }
    out_stream_.open(file_path, std::ios::binary | std::ios::trunc);
    if (!out_stream_.is_open()) {
        return false;
    }
    uint32_t magic = kFileMagic;
    uint32_t version = kFileVersion;
    out_stream_.write(reinterpret_cast<const char*>(&magic), sizeof(magic));
    out_stream_.write(reinterpret_cast<const char*>(&version), sizeof(version));
    records_written_ = 0;
    bytes_written_ = sizeof(magic) + sizeof(version);
    return out_stream_.good();
}

void RawSensorRecorder::close() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (out_stream_.is_open()) {
        out_stream_.flush();
        out_stream_.close();
    }
}

bool RawSensorRecorder::writeRecord(RawRecordType type, double host_time_sec, const uint8_t* payload, size_t len) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!out_stream_.is_open() || !payload || len == 0) {
        return false;
    }
    uint8_t t = static_cast<uint8_t>(type);
    uint32_t length32 = static_cast<uint32_t>(len);
    uint32_t crc = computeCrc32(payload, len);

    out_stream_.write(reinterpret_cast<const char*>(&t), sizeof(t));
    out_stream_.write(reinterpret_cast<const char*>(&host_time_sec), sizeof(host_time_sec));
    out_stream_.write(reinterpret_cast<const char*>(&length32), sizeof(length32));
    out_stream_.write(reinterpret_cast<const char*>(&crc), sizeof(crc));
    out_stream_.write(reinterpret_cast<const char*>(payload), static_cast<std::streamsize>(len));

    if (!out_stream_.good()) {
        return false;
    }
    records_written_++;
    bytes_written_ += sizeof(t) + sizeof(host_time_sec) + sizeof(length32) + sizeof(crc) + len;
    return true;
}

bool RawSensorRecorder::readAllRecords(const std::string& file_path, std::vector<RawRecordChunk>& out_records) {
    out_records.clear();
    std::ifstream in(file_path, std::ios::binary);
    if (!in.is_open()) return false;

    uint32_t magic = 0, version = 0;
    in.read(reinterpret_cast<char*>(&magic), sizeof(magic));
    in.read(reinterpret_cast<char*>(&version), sizeof(version));
    if (!in.good() || magic != kFileMagic || version != kFileVersion) {
        return false;
    }

    while (in.peek() != EOF) {
        uint8_t t = 0;
        double host_time = 0.0;
        uint32_t length32 = 0;
        uint32_t expected_crc = 0;

        in.read(reinterpret_cast<char*>(&t), sizeof(t));
        if (in.eof()) break;
        in.read(reinterpret_cast<char*>(&host_time), sizeof(host_time));
        in.read(reinterpret_cast<char*>(&length32), sizeof(length32));
        in.read(reinterpret_cast<char*>(&expected_crc), sizeof(expected_crc));
        if (!in.good() || length32 == 0 || length32 > 16 * 1024 * 1024) {
            return false;
        }

        RawRecordChunk chunk;
        chunk.type = static_cast<RawRecordType>(t);
        chunk.host_receive_time_sec = host_time;
        chunk.payload.resize(length32);
        in.read(reinterpret_cast<char*>(chunk.payload.data()), static_cast<std::streamsize>(length32));
        if (!in.good()) return false;

        uint32_t actual_crc = computeCrc32(chunk.payload.data(), chunk.payload.size());
        if (actual_crc != expected_crc) {
            return false;
        }
        out_records.push_back(std::move(chunk));
    }
    return true;
}

AiryUdpReceiver::AiryUdpReceiver(const AiryNetworkConfig& config) : config_(config) {}

AiryUdpReceiver::~AiryUdpReceiver() {
    stop();
}

void AiryUdpReceiver::setCallbacks(FrameCallback on_frame, ImuCallback on_imu, DifopCallback on_difop) {
    std::lock_guard<std::mutex> lock(decoder_mutex_);
    on_frame_ = std::move(on_frame);
    on_imu_ = std::move(on_imu);
    on_difop_ = std::move(on_difop);
}

void AiryUdpReceiver::setSecondaryFrameCallback(SecondaryFrameCallback on_secondary_frame) {
    std::lock_guard<std::mutex> lock(decoder_mutex_);
    on_secondary_frame_ = std::move(on_secondary_frame);
}

void AiryUdpReceiver::setSecondaryImuCallback(SecondaryImuCallback on_secondary_imu) {
    std::lock_guard<std::mutex> lock(decoder_mutex_);
    on_secondary_imu_ = std::move(on_secondary_imu);
}

void AiryUdpReceiver::setSecondaryDifopCallback(SecondaryDifopCallback on_secondary_difop) {
    std::lock_guard<std::mutex> lock(decoder_mutex_);
    on_secondary_difop_ = std::move(on_secondary_difop);
}

void AiryUdpReceiver::setMultiSourceDemuxEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(decoder_mutex_);
    multi_source_demux_ = enabled;
}

void AiryUdpReceiver::setExpectedPrimaryIp(const std::string& expected_ip, bool strict_match) {
    std::lock_guard<std::mutex> lock(decoder_mutex_);
    expected_primary_ip_ = expected_ip;
    strict_primary_ip_ = strict_match;
    if (strict_match && !expected_ip.empty()) {
        primary_source_ip_ = expected_ip;
    } else if (!expected_ip.empty() && !primary_source_ip_.empty() && primary_source_ip_ != expected_ip) {
        primary_source_ip_.clear();
    }
}

void AiryUdpReceiver::setSecondaryReservedIps(const std::vector<std::string>& reserved_ips) {
    std::lock_guard<std::mutex> lock(decoder_mutex_);
    secondary_reserved_ips_ = reserved_ips;
    if (!primary_source_ip_.empty() &&
        std::find(secondary_reserved_ips_.begin(), secondary_reserved_ips_.end(), primary_source_ip_) !=
            secondary_reserved_ips_.end()) {
        primary_source_ip_.clear();
    }
}

void AiryUdpReceiver::updateConfig(const AiryNetworkConfig& config) {
    const bool was_running = running_.load();
    if (was_running) stop();
    {
        std::lock_guard<std::mutex> lock(decoder_mutex_);
        config_ = config;
        primary_source_ip_.clear();
        extra_decoders_.clear();
        extra_frame_counts_.clear();
        discovered_ips_.clear();
    }
    if (was_running) start();
}

std::vector<std::string> AiryUdpReceiver::discoveredSourceIps() const {
    std::lock_guard<std::mutex> lock(decoder_mutex_);
    return discovered_ips_;
}

std::string AiryUdpReceiver::primarySourceIp() const {
    std::lock_guard<std::mutex> lock(decoder_mutex_);
    return primary_source_ip_;
}

uint64_t AiryUdpReceiver::secondaryFrameCountForIp(const std::string& ip) const {
    std::lock_guard<std::mutex> lock(decoder_mutex_);
    auto it = extra_frame_counts_.find(ip);
    return (it != extra_frame_counts_.end()) ? it->second : 0;
}

bool AiryUdpReceiver::start() {
    if (running_.load()) return true;
    running_.store(true);
    worker_thread_ = std::thread(&AiryUdpReceiver::receiveLoop, this);
    return true;
}

void AiryUdpReceiver::stop() {
    if (!running_.exchange(false)) return;
    if (worker_thread_.joinable()) {
        worker_thread_.join();
    }
    recorder_.close();
}

bool AiryUdpReceiver::startRawRecording(const std::string& raw_file_path) {
    return recorder_.openForWrite(raw_file_path);
}

void AiryUdpReceiver::stopRawRecording() {
    recorder_.close();
}

AiryPacketStats AiryUdpReceiver::getPacketStats() const {
    std::lock_guard<std::mutex> lock(decoder_mutex_);
    return decoder_.getStats();
}

core::AiryFactoryCalibration AiryUdpReceiver::getCalibration() const {
    std::lock_guard<std::mutex> lock(decoder_mutex_);
    return decoder_.getCalibration();
}

AiryEnvironmentMode AiryUdpReceiver::environmentMode() const {
    std::lock_guard<std::mutex> lock(decoder_mutex_);
    return decoder_.environmentMode();
}

std::string AiryUdpReceiver::liveAiryModeSummary() const {
    std::lock_guard<std::mutex> lock(decoder_mutex_);
    return decoder_.liveModeSummary();
}

bool AiryUdpReceiver::applyEnvironmentMode(AiryEnvironmentMode mode, std::string& out_status) {
    uint16_t target_rpm = 600;
    uint8_t target_ret = 0x04; // Strongest
    const char* mode_label = "Indoor/Survey (10Hz Strongest)";
    if (mode == AiryEnvironmentMode::OUTDOOR_FOLIAGE) {
        target_rpm = 600;
        target_ret = 0x00; // Dual Return
        mode_label = "Outdoor/Foliage (10Hz Dual Return)";
    } else if (mode == AiryEnvironmentMode::DRONE_HIGH_SPEED) {
        target_rpm = 1200;
        target_ret = 0x04; // Strongest @ 20Hz
        mode_label = "Drone/High-Speed (20Hz Strongest)";
    }

    std::array<uint8_t, AiryDecoder::kDifopPacketSize> base_difop{};
    bool used_live_difop = false;
    {
        std::lock_guard<std::mutex> lock(decoder_mutex_);
        decoder_.setEnvironmentMode(mode);
        if (has_raw_difop_) {
            base_difop = last_raw_difop_;
            used_live_difop = true;
        } else {
            AiryDecoder::buildDifopPacket(decoder_.getCalibration(), base_difop);
        }
    }

    std::array<uint8_t, AiryDecoder::kDifopPacketSize> ucwp{};
    AiryDecoder::buildUcwpFromDifop(base_difop, target_rpm, target_ret, ucwp);

    // Send 1248-byte UCWP UDP packet to sensor_ip:difop_port (default 192.168.1.200:7788)
#if defined(_WIN32)
    SOCKET s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s == INVALID_SOCKET) {
        out_status = std::string(mode_label) + " — SLAM tuned (UCWP socket failed)";
        return false;
    }
#else
    int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s < 0) {
        out_status = std::string(mode_label) + " — SLAM tuned (UCWP socket failed)";
        return false;
    }
#endif
    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(config_.difop_port);
    bool ip_ok = (inet_pton(AF_INET, config_.sensor_ip.c_str(), &dst.sin_addr) == 1);
    bool sent_ok = false;
    if (ip_ok) {
        int n = sendto(s, reinterpret_cast<const char*>(ucwp.data()),
                       static_cast<int>(ucwp.size()), 0,
                       reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
        sent_ok = (n == static_cast<int>(ucwp.size()));
    }
#if defined(_WIN32)
    closesocket(s);
#else
    close(s);
#endif

    if (sent_ok) {
        out_status = std::string(mode_label) + (used_live_difop
            ? " — UCWP sent to Airy!" : " — SLAM tuned + UCWP sent (connect Airy for DIFOP confirm)");
        return true;
    }
    out_status = std::string(mode_label) + " — SLAM tuned (Airy offline)";
    return false;
}

bool AiryUdpReceiver::replayRawFile(const std::string& raw_file_path,
                                    size_t& out_frames_decoded,
                                    size_t& out_imus_decoded) {
    out_frames_decoded = 0;
    out_imus_decoded = 0;
    std::vector<RawRecordChunk> records;
    if (!RawSensorRecorder::readAllRecords(raw_file_path, records)) {
        return false;
    }

    for (const auto& rec : records) {
        if (rec.type == RawRecordType::DIFOP_PACKET) {
            core::AiryFactoryCalibration cal;
            bool ok = false;
            DifopCallback cb;
            {
                std::lock_guard<std::mutex> lock(decoder_mutex_);
                ok = decoder_.decodeDifopPacket(rec.payload.data(), rec.payload.size(), cal);
                cb = on_difop_;
            }
            if (ok && cb) cb(cal);
        } else if (rec.type == RawRecordType::IMU_PACKET) {
            core::ImuMeasurement imu;
            bool ok = false;
            ImuCallback cb;
            {
                std::lock_guard<std::mutex> lock(decoder_mutex_);
                ok = decoder_.decodeImuPacket(rec.payload.data(), rec.payload.size(), imu);
                cb = on_imu_;
            }
            if (ok) {
                out_imus_decoded++;
                if (cb) cb(imu);
            }
        } else if (rec.type == RawRecordType::MSOP_PACKET) {
            std::vector<core::LidarPointXYZIRT> pkt_pts;
            bool completed = false;
            core::LidarFrame frame;
            bool ok = false;
            FrameCallback cb;
            {
                std::lock_guard<std::mutex> lock(decoder_mutex_);
                ok = decoder_.decodeMsopPacket(rec.payload.data(), rec.payload.size(), pkt_pts, completed, frame);
                cb = on_frame_;
            }
            if (ok && completed) {
                out_frames_decoded++;
                if (cb) cb(frame);
            }
        }
    }
    return true;
}

void AiryUdpReceiver::receiveLoop() {
#if defined(_WIN32)
    using SockType = SOCKET;
    static constexpr SockType kInvalidSock = INVALID_SOCKET;
#else
    using SockType = int;
    static constexpr SockType kInvalidSock = -1;
#endif

    auto openUdpSocket = [](uint16_t port) -> SockType {
        if (port == 0) return kInvalidSock;
        SockType s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (s == kInvalidSock) return kInvalidSock;
        int reuse = 1;
        setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));
#ifdef SO_REUSEPORT
        setsockopt(s, SOL_SOCKET, SO_REUSEPORT, reinterpret_cast<const char*>(&reuse), sizeof(reuse));
#endif
        int rcvbuf = 4 * 1024 * 1024;
        setsockopt(s, SOL_SOCKET, SO_RCVBUF, reinterpret_cast<const char*>(&rcvbuf), sizeof(rcvbuf));

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        addr.sin_port = htons(port);
        if (bind(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
#if defined(_WIN32)
            closesocket(s);
#else
            close(s);
#endif
            return kInvalidSock;
        }
        return s;
    };

    auto closeAllSockets = [&](SockType& ms, SockType& ds, SockType& is) {
#if defined(_WIN32)
        if (ms != kInvalidSock) { closesocket(ms); ms = kInvalidSock; }
        if (ds != kInvalidSock) { closesocket(ds); ds = kInvalidSock; }
        if (is != kInvalidSock) { closesocket(is); is = kInvalidSock; }
#else
        if (ms != kInvalidSock) { close(ms); ms = kInvalidSock; }
        if (ds != kInvalidSock) { close(ds); ds = kInvalidSock; }
        if (is != kInvalidSock) { close(is); is = kInvalidSock; }
#endif
    };

    SockType msop_sock = openUdpSocket(config_.msop_port);
    SockType difop_sock = openUdpSocket(config_.difop_port);
    SockType imu_sock = openUdpSocket(config_.imu_port);

    uint8_t buf[2048]{};
    auto last_rx_steady = std::chrono::steady_clock::now();
    auto last_rebind_steady = last_rx_steady;

    while (running_.load()) {
        fd_set rfds;
        FD_ZERO(&rfds);
        SockType max_fd = 0;
        if (msop_sock != kInvalidSock) { FD_SET(msop_sock, &rfds); if (msop_sock > max_fd) max_fd = msop_sock; }
        if (difop_sock != kInvalidSock) { FD_SET(difop_sock, &rfds); if (difop_sock > max_fd) max_fd = difop_sock; }
        if (imu_sock != kInvalidSock) { FD_SET(imu_sock, &rfds); if (imu_sock > max_fd) max_fd = imu_sock; }

        const auto now_steady = std::chrono::steady_clock::now();
        const double silent_sec = std::chrono::duration<double>(now_steady - last_rx_steady).count();
        const double since_rebind_sec = std::chrono::duration<double>(now_steady - last_rebind_steady).count();
        if (max_fd == 0 || (silent_sec > 3.5 && since_rebind_sec > 3.5)) {
            // Auto-rebind UDP sockets if iOS/OS recycled network interfaces during save/background/sleep
            closeAllSockets(msop_sock, difop_sock, imu_sock);
            msop_sock = openUdpSocket(config_.msop_port);
            difop_sock = openUdpSocket(config_.difop_port);
            imu_sock = openUdpSocket(config_.imu_port);
            last_rebind_steady = now_steady;
            if (msop_sock == kInvalidSock && difop_sock == kInvalidSock && imu_sock == kInvalidSock) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                continue;
            }
            continue;
        }

        timeval tv{};
        tv.tv_sec = 0;
        tv.tv_usec = 20000;  // 20 ms poll timeout
        int ready = select(static_cast<int>(max_fd + 1), &rfds, nullptr, nullptr, &tv);
        if (ready < 0) {
            // Socket error (e.g. EBADF/ENETDOWN after iOS sleep/adapter reset) -> force immediate rebind
            closeAllSockets(msop_sock, difop_sock, imu_sock);
            last_rebind_steady = now_steady - std::chrono::seconds(10);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }
        if (ready == 0) continue;
        last_rx_steady = now_steady;

        double now_sec = std::chrono::duration<double>(
            std::chrono::system_clock::now().time_since_epoch()).count();

        auto extractSrcIp = [](const sockaddr_in& addr) -> std::string {
            char ipbuf[INET_ADDRSTRLEN]{};
            if (inet_ntop(AF_INET, &addr.sin_addr, ipbuf, sizeof(ipbuf))) {
                return std::string(ipbuf);
            }
            return std::string();
        };

        auto isPrimarySenderLocked = [&](const std::string& src_ip) -> bool {
            if (src_ip.empty()) return true;
            if (std::find(discovered_ips_.begin(), discovered_ips_.end(), src_ip) == discovered_ips_.end()) {
                discovered_ips_.push_back(src_ip);
            }
            if (!multi_source_demux_) {
                if (primary_source_ip_.empty()) primary_source_ip_ = src_ip;
                return true;
            }
            if (strict_primary_ip_ && !expected_primary_ip_.empty()) {
                return (src_ip == expected_primary_ip_);
            }
            const bool is_reserved_secondary =
                (std::find(secondary_reserved_ips_.begin(), secondary_reserved_ips_.end(), src_ip) !=
                 secondary_reserved_ips_.end());
            if (is_reserved_secondary && src_ip != expected_primary_ip_) {
                return false;
            }
            if (primary_source_ip_.empty()) {
                primary_source_ip_ = src_ip;
                return true;
            }
            return (src_ip == primary_source_ip_);
        };

        if (msop_sock != kInvalidSock && FD_ISSET(msop_sock, &rfds)) {
            sockaddr_in src_addr{};
            socklen_t src_len = sizeof(src_addr);
            int n = recvfrom(msop_sock, reinterpret_cast<char*>(buf), sizeof(buf), 0,
                             reinterpret_cast<sockaddr*>(&src_addr), &src_len);
            if (n > 0) {
                const std::string src_ip = extractSrcIp(src_addr);
                std::vector<core::LidarPointXYZIRT> pkt_pts;
                bool sweep_done = false;
                core::LidarFrame completed_frame;
                bool is_primary = true;
                FrameCallback cb;
                SecondaryFrameCallback sec_cb;
                {
                    std::lock_guard<std::mutex> lock(decoder_mutex_);
                    is_primary = isPrimarySenderLocked(src_ip);
                    if (is_primary) {
                        if (recorder_.isOpen()) {
                            recorder_.writeRecord(RawRecordType::MSOP_PACKET, now_sec, buf, static_cast<size_t>(n));
                        }
                        decoder_.decodeMsopPacket(buf, static_cast<size_t>(n), pkt_pts, sweep_done, completed_frame);
                        cb = on_frame_;
                    } else {
                        auto& sec_dec = extra_decoders_[src_ip];
                        sec_dec.decodeMsopPacket(buf, static_cast<size_t>(n), pkt_pts, sweep_done, completed_frame);
                        if (sweep_done) {
                            extra_frame_counts_[src_ip]++;
                        }
                        sec_cb = on_secondary_frame_;
                    }
                }
                if (sweep_done) {
                    if (is_primary && cb) cb(completed_frame);
                    else if (!is_primary && sec_cb) sec_cb(src_ip, completed_frame);
                }
            }
        }

        if (difop_sock != kInvalidSock && FD_ISSET(difop_sock, &rfds)) {
            sockaddr_in src_addr{};
            socklen_t src_len = sizeof(src_addr);
            int n = recvfrom(difop_sock, reinterpret_cast<char*>(buf), sizeof(buf), 0,
                             reinterpret_cast<sockaddr*>(&src_addr), &src_len);
            if (n > 0) {
                const std::string src_ip = extractSrcIp(src_addr);
                core::AiryFactoryCalibration cal;
                bool ok = false;
                bool is_primary = true;
                DifopCallback cb;
                SecondaryDifopCallback sec_cb;
                {
                    std::lock_guard<std::mutex> lock(decoder_mutex_);
                    is_primary = isPrimarySenderLocked(src_ip);
                    if (is_primary) {
                        if (recorder_.isOpen()) {
                            recorder_.writeRecord(RawRecordType::DIFOP_PACKET, now_sec, buf, static_cast<size_t>(n));
                        }
                        ok = decoder_.decodeDifopPacket(buf, static_cast<size_t>(n), cal);
                        if (ok && static_cast<size_t>(n) == AiryDecoder::kDifopPacketSize) {
                            std::memcpy(last_raw_difop_.data(), buf, AiryDecoder::kDifopPacketSize);
                            has_raw_difop_ = true;
                        }
                        cb = on_difop_;
                    } else {
                        // Decode secondary Airy's own factory calibration into its dedicated decoder
                        ok = extra_decoders_[src_ip].decodeDifopPacket(buf, static_cast<size_t>(n), cal);
                        sec_cb = on_secondary_difop_;
                    }
                }
                if (ok) {
                    if (is_primary && cb) cb(cal);
                    else if (!is_primary && sec_cb) sec_cb(src_ip, cal);
                }
            }
        }

        if (imu_sock != kInvalidSock && FD_ISSET(imu_sock, &rfds)) {
            sockaddr_in src_addr{};
            socklen_t src_len = sizeof(src_addr);
            int n = recvfrom(imu_sock, reinterpret_cast<char*>(buf), sizeof(buf), 0,
                             reinterpret_cast<sockaddr*>(&src_addr), &src_len);
            if (n > 0) {
                const std::string src_ip = extractSrcIp(src_addr);
                core::ImuMeasurement imu;
                bool ok = false;
                bool is_primary = true;
                ImuCallback cb;
                SecondaryImuCallback sec_cb;
                {
                    std::lock_guard<std::mutex> lock(decoder_mutex_);
                    is_primary = isPrimarySenderLocked(src_ip);
                    if (is_primary) {
                        if (recorder_.isOpen()) {
                            recorder_.writeRecord(RawRecordType::IMU_PACKET, now_sec, buf, static_cast<size_t>(n));
                        }
                        ok = decoder_.decodeImuPacket(buf, static_cast<size_t>(n), imu);
                        cb = on_imu_;
                    } else {
                        ok = extra_decoders_[src_ip].decodeImuPacket(buf, static_cast<size_t>(n), imu);
                        sec_cb = on_secondary_imu_;
                    }
                }
                if (ok) {
                    if (is_primary && cb) cb(imu);
                    else if (!is_primary && sec_cb) sec_cb(src_ip, imu);
                }
            }
        }
    }

#if defined(_WIN32)
    if (msop_sock != kInvalidSock) closesocket(msop_sock);
    if (difop_sock != kInvalidSock) closesocket(difop_sock);
    if (imu_sock != kInvalidSock) closesocket(imu_sock);
#else
    if (msop_sock != kInvalidSock) close(msop_sock);
    if (difop_sock != kInvalidSock) close(difop_sock);
    if (imu_sock != kInvalidSock) close(imu_sock);
#endif
}

}  // namespace sensors
}  // namespace avscan
