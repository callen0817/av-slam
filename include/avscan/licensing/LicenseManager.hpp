#pragma once

#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace avscan {
namespace licensing {

// Centralized commercial license tiers — single AV Scan binary across all platforms
enum class LicensePlanId : uint8_t {
    AV_SCAN_FREE = 0,           // $0/yr — Native built-in sensors only (full AV SLAM + export)
    AV_SCAN_HARDWARE = 1,       // $3,000/yr ($1,500 Founders 100) — Registered AV scanAR owners
    AV_SCAN_UNIVERSAL = 2,      // $5,000/yr — Third-party external sensors
    AV_SLAM_OEM = 3,            // $10,000/yr + $25k/$20k integration — OEM SDK + redistribution
    AV_SCAN_HUB_BOUND = 4,      // Dedicated AV scanHUB / scanHUB Slim (exempt from 3-device/mo pool)
    AV_SCAN_COMP_UNLIMITED = 5  // Founder / Owner / Partner permanent complimentary full access
};

// Exact 8-value sensor origin taxonomy
enum class SensorOrigin : uint8_t {
    NATIVE = 0,                 // Integrated into host device (built-in webcam, iOS LiDAR/cams, host IMU/GPS)
    EXTERNAL_AV = 1,            // Artificial Vision hardware (Airy scanAR, 336L Stereo, AV Shutter 360, Dual RTK)
    EXTERNAL_THIRD_PARTY = 2,   // Independently purchased external sensor (USB webcam, RealSense, VITURE XR)
    EXTERNAL_NETWORK = 3,       // Ethernet / Wi-Fi / UDP network-streamed sensor
    VIRTUAL = 4,                // Virtual camera or simulated live sensor feed
    RECORDED = 5,               // Previously recorded local dataset / existing project
    PERIPHERAL = 6,             // Non-sensing accessory (monitor, AR glasses as display, SSD, hub, mouse)
    UNKNOWN = 7                 // Unverified live sensor — defaults to requiring paid license
};

struct LicenseEntitlements {
    bool native_sensors{true};
    bool external_sensors{false};
    bool external_mount_control{false};
    bool av_scan_application{true};
    bool av_slam_oem_sdk{false};
    bool custom_integration{false};
    bool ai_support{true};
    bool remote_support{false};
    bool software_updates{true};
};

struct LicenseLease {
    std::string account_email;
    std::string auth_provider{"none"};  // "google" | "apple" | "email" | "product_key" | "comp_grant"
    std::string product_key;
    LicensePlanId plan_id{LicensePlanId::AV_SCAN_FREE};
    bool is_founders_100{false};
    bool is_permanent_comp{false};      // Owner / Partner permanent full access (never expires, no device cap)
    bool is_scanhub_exempt{false};      // AV scanHUB hardware-bound code (exempt from 3-device/mo pool)
    std::string comp_grant_label;       // e.g. "Founder Owner" or "Partner: <Org>"
    std::string host_device_id;
    int64_t issued_utc_sec{0};
    int64_t lease_expires_utc_sec{0};   // min(issued + 24h, subscription_paid_through) unless permanent_comp
    int64_t subscription_paid_through_utc_sec{0};
    uint32_t registered_scanar_count{0};
    uint32_t monthly_devices_used{1};
    uint32_t monthly_devices_limit{3};  // 3 + max(0, registered_scanar_count - 1)
    std::string signature_hex;          // HMAC-SHA256 / server signature over canonical payload
};

struct EntitlementCheckResult {
    bool allowed{false};
    SensorOrigin origin{SensorOrigin::UNKNOWN};
    LicensePlanId active_plan{LicensePlanId::AV_SCAN_FREE};
    std::string reason;
    std::string upgrade_prompt;
};

class LicenseManager {
public:
    static constexpr int64_t kMaxOfflineLeaseSec = 24 * 3600; // 24 hours max offline lease

    static LicenseManager& instance();

    // Initialize local license cache path (e.g., AppData/AV_Scan or iOS Documents)
    void initialize(const std::string& storage_dir, const std::string& host_device_id = "");

    // Current state & entitlements
    LicenseLease currentLease() const;
    LicensePlanId effectivePlan(int64_t now_utc_sec = 0) const;
    LicenseEntitlements currentEntitlements(int64_t now_utc_sec = 0) const;
    bool isLeaseValid(int64_t now_utc_sec = 0) const;
    bool isClockTampered() const;
    int64_t remainingOfflineLeaseSec(int64_t now_utc_sec = 0) const;
    std::string hostDeviceId() const;
    std::string shortBadgeLabel(int64_t now_utc_sec = 0) const;
    std::string statusSummary(int64_t now_utc_sec = 0) const;

    // Core enforcement check called by avslam_core & platform sensor adapters
    EntitlementCheckResult checkSensorEntitlement(SensorOrigin origin,
                                                  const std::string& sensor_name,
                                                  int64_t now_utc_sec = 0) const;

    // Activate a signed offline Founder / Partner permanent complimentary key (AVCOMP-...)
    // OR a paid product key (AVSC-...) when verified by server lease
    bool activateProductKey(const std::string& key,
                            const std::string& account_email,
                            const std::string& auth_provider,
                            std::string& out_message,
                            int64_t now_utc_sec = 0);

    // Apply a server-issued signed lease (from admin.artificialviz.com / Supabase Edge Function)
    bool applySignedServerLease(const LicenseLease& lease,
                                std::string& out_message,
                                int64_t now_utc_sec = 0);

    // Sign out / revert cleanly to AV_SCAN_FREE (never deletes customer scan data)
    void signOutToFree();

    // Helper math for monthly host-switching quota: 3 + max(0, scanAR_count - 1)
    static uint32_t computeMonthlyDeviceLimit(uint32_t registered_scanar_count);
    static int64_t computeOfflineLeaseExpiry(int64_t issued_utc_sec,
                                             int64_t subscription_paid_through_utc_sec,
                                             bool is_permanent_comp);

    // Deterministic key & signature helpers (used by admin grant generator & verifier)
    static std::string generateSignedCompKey(const std::string& role_tag, const std::string& grantee_slug);
    static bool verifySignedCompKey(const std::string& key, std::string& out_role_tag, std::string& out_grantee);
    static std::string signLeasePayload(const LicenseLease& lease);
    static bool verifyLeaseSignature(const LicenseLease& lease);

    static std::string planToString(LicensePlanId plan);
    static std::string originToString(SensorOrigin origin);

    // For deterministic unit testing of 24h lease expiry and clock-rollback protection
    void recordObservedUtcTime(int64_t now_utc_sec);

private:
    LicenseManager() = default;
    static int64_t currentUtcSec();
    static std::string detectDefaultHostId();
    static std::string canonicalLeaseString(const LicenseLease& lease);
    static std::string hmacSha256Hex(const std::string& key, const std::string& msg);
    bool loadFromDiskLocked();
    bool saveToDiskLocked() const;

    mutable std::mutex mutex_;
    std::string storage_dir_;
    std::string host_device_id_;
    LicenseLease lease_{};
    int64_t high_water_utc_sec_{0};
    bool clock_tampered_{false};
};

} // namespace licensing
} // namespace avscan
