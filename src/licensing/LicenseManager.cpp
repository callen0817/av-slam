#include "avscan/licensing/LicenseManager.hpp"
#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

#if defined(_WIN32)
#include <windows.h>
#elif defined(__APPLE__) || defined(__linux__)
#include <unistd.h>
#endif

namespace fs = std::filesystem;

namespace avscan {
namespace licensing {

namespace {

// Self-contained FIPS 180-4 SHA-256 + RFC 2104 HMAC-SHA256 (zero external crypto dependencies)
struct Sha256 {
    static constexpr uint32_t kK[64] = {
        0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
        0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
        0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
        0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
        0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
        0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
        0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
        0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2
    };

    static inline uint32_t rotr(uint32_t x, uint32_t n) { return (x >> n) | (x << (32 - n)); }

    static std::array<uint8_t, 32> digest(const uint8_t* data, size_t len) {
        uint32_t h[8] = {
            0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
            0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19
        };
        std::vector<uint8_t> msg(data, data + len);
        msg.push_back(0x80);
        while ((msg.size() % 64) != 56) msg.push_back(0x00);
        uint64_t bit_len = static_cast<uint64_t>(len) * 8ULL;
        for (int i = 7; i >= 0; --i) msg.push_back(static_cast<uint8_t>((bit_len >> (i * 8)) & 0xFF));

        for (size_t off = 0; off < msg.size(); off += 64) {
            uint32_t w[64]{};
            for (int i = 0; i < 16; ++i) {
                w[i] = (static_cast<uint32_t>(msg[off + i * 4]) << 24) |
                       (static_cast<uint32_t>(msg[off + i * 4 + 1]) << 16) |
                       (static_cast<uint32_t>(msg[off + i * 4 + 2]) << 8) |
                       static_cast<uint32_t>(msg[off + i * 4 + 3]);
            }
            for (int i = 16; i < 64; ++i) {
                uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
                uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
                w[i] = w[i - 16] + s0 + w[i - 7] + s1;
            }
            uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
            for (int i = 0; i < 64; ++i) {
                uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
                uint32_t ch = (e & f) ^ ((~e) & g);
                uint32_t temp1 = hh + S1 + ch + kK[i] + w[i];
                uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
                uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
                uint32_t temp2 = S0 + maj;
                hh = g; g = f; f = e; e = d + temp1;
                d = c; c = b; b = a; a = temp1 + temp2;
            }
            h[0] += a; h[1] += b; h[2] += c; h[3] += d;
            h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
        }
        std::array<uint8_t, 32> out{};
        for (int i = 0; i < 8; ++i) {
            out[i * 4 + 0] = static_cast<uint8_t>((h[i] >> 24) & 0xFF);
            out[i * 4 + 1] = static_cast<uint8_t>((h[i] >> 16) & 0xFF);
            out[i * 4 + 2] = static_cast<uint8_t>((h[i] >> 8) & 0xFF);
            out[i * 4 + 3] = static_cast<uint8_t>(h[i] & 0xFF);
        }
        return out;
    }
};

std::string bytesToHex(const uint8_t* data, size_t len) {
    static const char* kHex = "0123456789ABCDEF";
    std::string s;
    s.reserve(len * 2);
    for (size_t i = 0; i < len; ++i) {
        s.push_back(kHex[(data[i] >> 4) & 0xF]);
        s.push_back(kHex[data[i] & 0xF]);
    }
    return s;
}

std::string toUpperTrim(std::string s) {
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) s.erase(s.begin());
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) s.pop_back();
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        return static_cast<char>(std::toupper(c));
    });
    return s;
}

// Verification salt for local signed leases & permanent Founder/Partner comp keys
// (In production, server-issued leases are also signed by AV_ADMIN_SIGNING_SECRET / Ed25519)
const std::string kAvLicenseSigningContext = "AV_SCAN_ENTITLEMENT_V1_2026_ARTIFICIAL_VISION";

} // namespace

LicenseManager& LicenseManager::instance() {
    static LicenseManager inst;
    return inst;
}

int64_t LicenseManager::currentUtcSec() {
    using namespace std::chrono;
    return duration_cast<seconds>(system_clock::now().time_since_epoch()).count();
}

std::string LicenseManager::detectDefaultHostId() {
    std::string raw = "AVHOST";
#if defined(_WIN32)
    char comp[256]{};
    DWORD sz = sizeof(comp);
    if (GetComputerNameA(comp, &sz)) raw += std::string("_WIN_") + comp;
#elif defined(__APPLE__)
    char host[256]{};
    if (gethostname(host, sizeof(host) - 1) == 0) raw += std::string("_IOS_") + host;
#elif defined(__linux__)
    char host[256]{};
    if (gethostname(host, sizeof(host) - 1) == 0) raw += std::string("_LNX_") + host;
#endif
    auto h = Sha256::digest(reinterpret_cast<const uint8_t*>(raw.data()), raw.size());
    return bytesToHex(h.data(), 8); // 16-char stable host fingerprint
}

std::string LicenseManager::hmacSha256Hex(const std::string& key, const std::string& msg) {
    uint8_t k_pad[64]{};
    if (key.size() > 64) {
        auto kh = Sha256::digest(reinterpret_cast<const uint8_t*>(key.data()), key.size());
        std::memcpy(k_pad, kh.data(), 32);
    } else {
        std::memcpy(k_pad, key.data(), key.size());
    }
    std::vector<uint8_t> inner(64 + msg.size());
    std::vector<uint8_t> outer(64 + 32);
    for (int i = 0; i < 64; ++i) {
        inner[i] = k_pad[i] ^ 0x36u;
        outer[i] = k_pad[i] ^ 0x5cu;
    }
    std::memcpy(inner.data() + 64, msg.data(), msg.size());
    auto in_dig = Sha256::digest(inner.data(), inner.size());
    std::memcpy(outer.data() + 64, in_dig.data(), 32);
    auto out_dig = Sha256::digest(outer.data(), outer.size());
    return bytesToHex(out_dig.data(), 32);
}

std::string LicenseManager::canonicalLeaseString(const LicenseLease& lease) {
    std::ostringstream ss;
    ss << lease.account_email << "|"
       << lease.auth_provider << "|"
       << lease.product_key << "|"
       << static_cast<int>(lease.plan_id) << "|"
       << (lease.is_founders_100 ? 1 : 0) << "|"
       << (lease.is_permanent_comp ? 1 : 0) << "|"
       << (lease.is_scanhub_exempt ? 1 : 0) << "|"
       << lease.comp_grant_label << "|"
       << lease.host_device_id << "|"
       << lease.issued_utc_sec << "|"
       << lease.lease_expires_utc_sec << "|"
       << lease.subscription_paid_through_utc_sec << "|"
       << lease.registered_scanar_count << "|"
       << lease.monthly_devices_used << "|"
       << lease.monthly_devices_limit;
    return ss.str();
}

std::string LicenseManager::signLeasePayload(const LicenseLease& lease) {
    return hmacSha256Hex(kAvLicenseSigningContext, canonicalLeaseString(lease));
}

bool LicenseManager::verifyLeaseSignature(const LicenseLease& lease) {
    if (lease.plan_id == LicensePlanId::AV_SCAN_FREE) return true;
    if (lease.signature_hex.empty()) return false;
    return toUpperTrim(lease.signature_hex) == signLeasePayload(lease);
}

std::string LicenseManager::generateSignedCompKey(const std::string& role_tag, const std::string& grantee_slug) {
    std::string role = toUpperTrim(role_tag);
    std::string slug = toUpperTrim(grantee_slug);
    if (role.empty()) role = "PARTNER";
    if (slug.empty()) slug = "AV";
    // Strip dashes from role/slug for clean format AVCOMP-<ROLE>-<SLUG>-<8HEX>
    role.erase(std::remove(role.begin(), role.end(), '-'), role.end());
    slug.erase(std::remove(slug.begin(), slug.end(), '-'), slug.end());
    std::string body = "AVCOMP-" + role + "-" + slug;
    std::string sig = hmacSha256Hex(kAvLicenseSigningContext + ":COMP", body).substr(0, 8);
    return body + "-" + sig;
}

bool LicenseManager::verifySignedCompKey(const std::string& key, std::string& out_role_tag, std::string& out_grantee) {
    std::string k = toUpperTrim(key);
    // Format: AVCOMP-<ROLE>-<GRANTEE>-<8HEX>
    if (k.rfind("AVCOMP-", 0) != 0) return false;
    std::vector<std::string> parts;
    std::stringstream ss(k);
    std::string tok;
    while (std::getline(ss, tok, '-')) parts.push_back(tok);
    if (parts.size() != 4) return false;
    if (parts[0] != "AVCOMP" || parts[1].empty() || parts[2].empty() || parts[3].size() != 8) return false;
    std::string body = parts[0] + "-" + parts[1] + "-" + parts[2];
    std::string expected = hmacSha256Hex(kAvLicenseSigningContext + ":COMP", body).substr(0, 8);
    if (parts[3] != expected) return false;
    out_role_tag = parts[1];
    out_grantee = parts[2];
    return true;
}

uint32_t LicenseManager::computeMonthlyDeviceLimit(uint32_t registered_scanar_count) {
    return 3u + (registered_scanar_count > 1u ? (registered_scanar_count - 1u) : 0u);
}

int64_t LicenseManager::computeOfflineLeaseExpiry(int64_t issued_utc_sec,
                                                  int64_t subscription_paid_through_utc_sec,
                                                  bool is_permanent_comp) {
    if (is_permanent_comp) return 0; // 0 = no expiration
    int64_t cap_24h = issued_utc_sec + kMaxOfflineLeaseSec;
    if (subscription_paid_through_utc_sec > 0) {
        return std::min(cap_24h, subscription_paid_through_utc_sec);
    }
    return cap_24h;
}

void LicenseManager::initialize(const std::string& storage_dir, const std::string& host_device_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    storage_dir_ = storage_dir;
    host_device_id_ = host_device_id.empty() ? detectDefaultHostId() : host_device_id;
    lease_ = LicenseLease{};
    lease_.plan_id = LicensePlanId::AV_SCAN_FREE;
    lease_.host_device_id = host_device_id_;
    high_water_utc_sec_ = currentUtcSec();
    clock_tampered_ = false;
    loadFromDiskLocked();
}

void LicenseManager::recordObservedUtcTime(int64_t now_utc_sec) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (high_water_utc_sec_ > 0 && now_utc_sec + 300 < high_water_utc_sec_) {
        // OS clock was rolled back > 5 minutes -> reject offline lease extension
        clock_tampered_ = true;
    } else if (now_utc_sec > high_water_utc_sec_) {
        high_water_utc_sec_ = now_utc_sec;
    }
}

LicenseLease LicenseManager::currentLease() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return lease_;
}

std::string LicenseManager::hostDeviceId() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return host_device_id_;
}

bool LicenseManager::isClockTampered() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return clock_tampered_;
}

bool LicenseManager::isLeaseValid(int64_t now_utc_sec) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (lease_.plan_id == LicensePlanId::AV_SCAN_FREE) return true;
    if (!verifyLeaseSignature(lease_)) return false;
    if (lease_.is_permanent_comp || lease_.plan_id == LicensePlanId::AV_SCAN_COMP_UNLIMITED) return true;
    if (clock_tampered_) return false;

    int64_t now = (now_utc_sec > 0) ? now_utc_sec : currentUtcSec();
    if (high_water_utc_sec_ > 0 && now + 300 < high_water_utc_sec_) return false;
    if (lease_.lease_expires_utc_sec > 0 && now > lease_.lease_expires_utc_sec) return false;
    if (lease_.subscription_paid_through_utc_sec > 0 && now > lease_.subscription_paid_through_utc_sec) return false;
    if (!lease_.host_device_id.empty() && !host_device_id_.empty() && lease_.host_device_id != host_device_id_) {
        return false;
    }
    return true;
}

int64_t LicenseManager::remainingOfflineLeaseSec(int64_t now_utc_sec) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (lease_.is_permanent_comp || lease_.plan_id == LicensePlanId::AV_SCAN_COMP_UNLIMITED) return -1;
    if (lease_.plan_id == LicensePlanId::AV_SCAN_FREE) return 0;
    int64_t now = (now_utc_sec > 0) ? now_utc_sec : currentUtcSec();
    return std::max<int64_t>(0, lease_.lease_expires_utc_sec - now);
}

LicensePlanId LicenseManager::effectivePlan(int64_t now_utc_sec) const {
    if (!isLeaseValid(now_utc_sec)) {
        return LicensePlanId::AV_SCAN_FREE;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    return lease_.plan_id;
}

LicenseEntitlements LicenseManager::currentEntitlements(int64_t now_utc_sec) const {
    LicensePlanId plan = effectivePlan(now_utc_sec);
    LicenseEntitlements ent{};
    ent.native_sensors = true;
    ent.av_scan_application = true;
    ent.ai_support = true;
    ent.software_updates = true;

    switch (plan) {
        case LicensePlanId::AV_SCAN_FREE:
            ent.external_sensors = false;
            ent.external_mount_control = false;
            ent.remote_support = false;
            break;
        case LicensePlanId::AV_SCAN_HARDWARE:
        case LicensePlanId::AV_SCAN_UNIVERSAL:
        case LicensePlanId::AV_SCAN_HUB_BOUND:
            ent.external_sensors = true;
            ent.external_mount_control = true;
            ent.remote_support = true;
            break;
        case LicensePlanId::AV_SLAM_OEM:
        case LicensePlanId::AV_SCAN_COMP_UNLIMITED:
            ent.external_sensors = true;
            ent.external_mount_control = true;
            ent.av_slam_oem_sdk = true;
            ent.custom_integration = true;
            ent.remote_support = true;
            break;
    }
    return ent;
}

EntitlementCheckResult LicenseManager::checkSensorEntitlement(SensorOrigin origin,
                                                              const std::string& sensor_name,
                                                              int64_t now_utc_sec) const {
    EntitlementCheckResult res;
    res.origin = origin;
    res.active_plan = effectivePlan(now_utc_sec);
    const auto ent = currentEntitlements(now_utc_sec);

    if (origin == SensorOrigin::NATIVE ||
        origin == SensorOrigin::PERIPHERAL ||
        origin == SensorOrigin::RECORDED) {
        res.allowed = true;
        res.reason = "Authorized (" + originToString(origin) + ")";
        return res;
    }

    if (ent.external_sensors) {
        res.allowed = true;
        res.reason = "Authorized (" + planToString(res.active_plan) + ")";
        return res;
    }

    res.allowed = false;
    bool was_paid_expired = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        was_paid_expired = (lease_.plan_id != LicensePlanId::AV_SCAN_FREE);
    }
    if (was_paid_expired) {
        res.reason = "Offline 24h lease or subscription expired for " + sensor_name;
        res.upgrade_prompt =
            "Your AV Scan lease or subscription has expired. Native-sensor scanning and access to your "
            "existing projects remain available. Connect briefly to refresh or renew to restore external sensors.";
    } else if (origin == SensorOrigin::EXTERNAL_AV) {
        res.reason = "External AV hardware (" + sensor_name + ") requires paid AV Scan license";
        res.upgrade_prompt =
            "AV Scan Free supports sensors built into your device. Register your AV scanAR device to qualify "
            "for preferred AV Scan pricing ($3,000/yr, or $1,500/yr Founders 100), or enter a Product Key.";
    } else {
        res.reason = "External sensor (" + sensor_name + ") requires paid AV Scan license";
        res.upgrade_prompt =
            "AV Scan Free supports sensors built into your device. Upgrade to AV Scan Universal ($5,000/yr) "
            "to connect external LiDAR, cameras, IMUs, GPS and other professional scanning equipment.";
    }
    return res;
}

bool LicenseManager::activateProductKey(const std::string& key,
                                        const std::string& account_email,
                                        const std::string& auth_provider,
                                        std::string& out_message,
                                        int64_t now_utc_sec) {
    std::string k = toUpperTrim(key);
    int64_t now = (now_utc_sec > 0) ? now_utc_sec : currentUtcSec();

    // 1. Check signed permanent Owner / Partner Complimentary Grant Key (AVCOMP-<ROLE>-<GRANTEE>-<8HEX>)
    std::string role, grantee;
    if (verifySignedCompKey(k, role, grantee)) {
        std::lock_guard<std::mutex> lock(mutex_);
        lease_ = LicenseLease{};
        lease_.account_email = account_email.empty() ? (grantee + "@artificialviz.com") : account_email;
        lease_.auth_provider = auth_provider.empty() ? "comp_grant" : auth_provider;
        lease_.product_key = k;
        lease_.plan_id = LicensePlanId::AV_SCAN_COMP_UNLIMITED;
        lease_.is_permanent_comp = true;
        lease_.is_scanhub_exempt = true;
        lease_.comp_grant_label = role + " (" + grantee + ")";
        lease_.host_device_id = host_device_id_;
        lease_.issued_utc_sec = now;
        lease_.lease_expires_utc_sec = 0;
        lease_.subscription_paid_through_utc_sec = 0;
        lease_.monthly_devices_used = 1;
        lease_.monthly_devices_limit = 999;
        lease_.signature_hex = signLeasePayload(lease_);
        clock_tampered_ = false;
        saveToDiskLocked();
        out_message = "Activated Permanent Complimentary Access: " + lease_.comp_grant_label + " (All sensors & features unlocked)";
        return true;
    }

    // 2. Standard paid product keys (AVSC-...) require online claim against admin.artificialviz.com
    if (k.rfind("AVSC-", 0) == 0 && k.size() >= 14) {
        out_message = "Product key format valid — sign in online to claim your 24-hour active host lease on admin.artificialviz.com.";
        return false;
    }

    out_message = "Invalid product key or partner grant code.";
    return false;
}

bool LicenseManager::applySignedServerLease(const LicenseLease& lease,
                                            std::string& out_message,
                                            int64_t now_utc_sec) {
    if (!verifyLeaseSignature(lease)) {
        out_message = "License signature verification failed (tampered or invalid token).";
        return false;
    }
    int64_t now = (now_utc_sec > 0) ? now_utc_sec : currentUtcSec();
    std::lock_guard<std::mutex> lock(mutex_);
    lease_ = lease;
    if (lease_.host_device_id.empty()) lease_.host_device_id = host_device_id_;
    if (now > high_water_utc_sec_) high_water_utc_sec_ = now;
    clock_tampered_ = false;
    saveToDiskLocked();
    out_message = "Activated " + planToString(lease_.plan_id) + " on host " + host_device_id_;
    return true;
}

void LicenseManager::signOutToFree() {
    std::lock_guard<std::mutex> lock(mutex_);
    lease_ = LicenseLease{};
    lease_.plan_id = LicensePlanId::AV_SCAN_FREE;
    lease_.host_device_id = host_device_id_;
    clock_tampered_ = false;
    saveToDiskLocked();
}

std::string LicenseManager::shortBadgeLabel(int64_t now_utc_sec) const {
    auto plan = effectivePlan(now_utc_sec);
    switch (plan) {
        case LicensePlanId::AV_SCAN_FREE: return "FREE";
        case LicensePlanId::AV_SCAN_HARDWARE: return "scanAR PRO";
        case LicensePlanId::AV_SCAN_UNIVERSAL: return "UNIVERSAL";
        case LicensePlanId::AV_SLAM_OEM: return "OEM";
        case LicensePlanId::AV_SCAN_HUB_BOUND: return "scanHUB";
        case LicensePlanId::AV_SCAN_COMP_UNLIMITED: return "OWNER/COMP";
    }
    return "FREE";
}

std::string LicenseManager::statusSummary(int64_t now_utc_sec) const {
    auto plan = effectivePlan(now_utc_sec);
    std::lock_guard<std::mutex> lock(mutex_);
    if (plan == LicensePlanId::AV_SCAN_COMP_UNLIMITED) {
        return "Permanent Unlimited (" + lease_.comp_grant_label + ")";
    }
    if (plan == LicensePlanId::AV_SCAN_FREE) {
        return "AV Scan Free (Native built-in sensors only)";
    }
    int64_t now = (now_utc_sec > 0) ? now_utc_sec : currentUtcSec();
    int64_t rem = std::max<int64_t>(0, lease_.lease_expires_utc_sec - now);
    double hrs = static_cast<double>(rem) / 3600.0;
    char buf[160]{};
    std::snprintf(buf, sizeof(buf), "%s | Offline Lease: %.1fh | Devices: %u/%u%s",
                  planToString(plan).c_str(), hrs,
                  lease_.monthly_devices_used, lease_.monthly_devices_limit,
                  lease_.is_scanhub_exempt ? " (scanHUB Exempt)" : "");
    return buf;
}

std::string LicenseManager::planToString(LicensePlanId plan) {
    switch (plan) {
        case LicensePlanId::AV_SCAN_FREE: return "AV_SCAN_FREE";
        case LicensePlanId::AV_SCAN_HARDWARE: return "AV_SCAN_HARDWARE";
        case LicensePlanId::AV_SCAN_UNIVERSAL: return "AV_SCAN_UNIVERSAL";
        case LicensePlanId::AV_SLAM_OEM: return "AV_SLAM_OEM";
        case LicensePlanId::AV_SCAN_HUB_BOUND: return "AV_SCAN_HUB_BOUND";
        case LicensePlanId::AV_SCAN_COMP_UNLIMITED: return "AV_SCAN_COMP_UNLIMITED";
    }
    return "AV_SCAN_FREE";
}

std::string LicenseManager::originToString(SensorOrigin origin) {
    switch (origin) {
        case SensorOrigin::NATIVE: return "NATIVE";
        case SensorOrigin::EXTERNAL_AV: return "EXTERNAL_AV";
        case SensorOrigin::EXTERNAL_THIRD_PARTY: return "EXTERNAL_THIRD_PARTY";
        case SensorOrigin::EXTERNAL_NETWORK: return "EXTERNAL_NETWORK";
        case SensorOrigin::VIRTUAL: return "VIRTUAL";
        case SensorOrigin::RECORDED: return "RECORDED";
        case SensorOrigin::PERIPHERAL: return "PERIPHERAL";
        case SensorOrigin::UNKNOWN: return "UNKNOWN";
    }
    return "UNKNOWN";
}

bool LicenseManager::saveToDiskLocked() const {
    if (storage_dir_.empty()) return false;
    std::error_code ec;
    fs::create_directories(storage_dir_, ec);
    fs::path p = fs::path(storage_dir_) / "av_scan_license.dat";
    std::ofstream out(p.string(), std::ios::trunc);
    if (!out.is_open()) return false;
    out << "email=" << lease_.account_email << "\n"
        << "provider=" << lease_.auth_provider << "\n"
        << "key=" << lease_.product_key << "\n"
        << "plan=" << static_cast<int>(lease_.plan_id) << "\n"
        << "founders=" << (lease_.is_founders_100 ? 1 : 0) << "\n"
        << "comp=" << (lease_.is_permanent_comp ? 1 : 0) << "\n"
        << "scanhub=" << (lease_.is_scanhub_exempt ? 1 : 0) << "\n"
        << "label=" << lease_.comp_grant_label << "\n"
        << "host=" << lease_.host_device_id << "\n"
        << "issued=" << lease_.issued_utc_sec << "\n"
        << "expires=" << lease_.lease_expires_utc_sec << "\n"
        << "paid_through=" << lease_.subscription_paid_through_utc_sec << "\n"
        << "scanar_cnt=" << lease_.registered_scanar_count << "\n"
        << "dev_used=" << lease_.monthly_devices_used << "\n"
        << "dev_lim=" << lease_.monthly_devices_limit << "\n"
        << "sig=" << lease_.signature_hex << "\n"
        << "hw_utc=" << high_water_utc_sec_ << "\n";
    return out.good();
}

bool LicenseManager::loadFromDiskLocked() {
    if (storage_dir_.empty()) return false;
    fs::path p = fs::path(storage_dir_) / "av_scan_license.dat";
    std::ifstream in(p.string());
    if (!in.is_open()) return false;
    LicenseLease loaded{};
    int64_t saved_hw = 0;
    std::string line;
    while (std::getline(in, line)) {
        auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string k = line.substr(0, eq);
        std::string v = line.substr(eq + 1);
        try {
            if (k == "email") loaded.account_email = v;
            else if (k == "provider") loaded.auth_provider = v;
            else if (k == "key") loaded.product_key = v;
            else if (k == "plan") loaded.plan_id = static_cast<LicensePlanId>(std::stoi(v));
            else if (k == "founders") loaded.is_founders_100 = (std::stoi(v) != 0);
            else if (k == "comp") loaded.is_permanent_comp = (std::stoi(v) != 0);
            else if (k == "scanhub") loaded.is_scanhub_exempt = (std::stoi(v) != 0);
            else if (k == "label") loaded.comp_grant_label = v;
            else if (k == "host") loaded.host_device_id = v;
            else if (k == "issued") loaded.issued_utc_sec = std::stoll(v);
            else if (k == "expires") loaded.lease_expires_utc_sec = std::stoll(v);
            else if (k == "paid_through") loaded.subscription_paid_through_utc_sec = std::stoll(v);
            else if (k == "scanar_cnt") loaded.registered_scanar_count = static_cast<uint32_t>(std::stoul(v));
            else if (k == "dev_used") loaded.monthly_devices_used = static_cast<uint32_t>(std::stoul(v));
            else if (k == "dev_lim") loaded.monthly_devices_limit = static_cast<uint32_t>(std::stoul(v));
            else if (k == "sig") loaded.signature_hex = v;
            else if (k == "hw_utc") saved_hw = std::stoll(v);
        } catch (...) {}
    }
    if (saved_hw > high_water_utc_sec_) {
        if (high_water_utc_sec_ > 0 && high_water_utc_sec_ + 300 < saved_hw) {
            clock_tampered_ = true;
        }
        high_water_utc_sec_ = saved_hw;
    }
    if (verifyLeaseSignature(loaded)) {
        lease_ = loaded;
        return true;
    }
    return false;
}

} // namespace licensing
} // namespace avscan
