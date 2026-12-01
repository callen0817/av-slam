#include "avscan/licensing/LicenseManager.hpp"
#include <cassert>
#include <cstdio>
#include <filesystem>

using namespace avscan::licensing;

int main() {
    std::string tmpDir = (std::filesystem::temp_directory_path() / "av_scan_license_test").string();
    std::error_code ec;
    std::filesystem::remove_all(tmpDir, ec);

    auto& lm = LicenseManager::instance();
    lm.initialize(tmpDir, "HOST_TEST_A");
    const int64_t t0 = 1800000000;

    // 1. Free tier: Native sensors, peripherals, and recorded datasets PASS; external sensors BLOCKED
    assert(lm.effectivePlan(t0) == LicensePlanId::AV_SCAN_FREE);
    assert(lm.checkSensorEntitlement(SensorOrigin::NATIVE, "Laptop Webcam", t0).allowed);
    assert(lm.checkSensorEntitlement(SensorOrigin::NATIVE, "iPhone LiDAR", t0).allowed);
    assert(lm.checkSensorEntitlement(SensorOrigin::PERIPHERAL, "AR Glasses Display", t0).allowed);
    assert(lm.checkSensorEntitlement(SensorOrigin::PERIPHERAL, "External SSD", t0).allowed);
    assert(lm.checkSensorEntitlement(SensorOrigin::RECORDED, "Existing Scan", t0).allowed);
    assert(!lm.checkSensorEntitlement(SensorOrigin::EXTERNAL_AV, "RoboSense Airy", t0).allowed);
    assert(!lm.checkSensorEntitlement(SensorOrigin::EXTERNAL_THIRD_PARTY, "USB Webcam", t0).allowed);
    assert(!lm.checkSensorEntitlement(SensorOrigin::EXTERNAL_NETWORK, "UDP LiDAR", t0).allowed);
    assert(!lm.checkSensorEntitlement(SensorOrigin::UNKNOWN, "Unknown Sensor", t0).allowed);

    // 2. Paid server lease: 24h offline cap = min(24h, sub_end)
    LicenseLease paid{};
    paid.account_email = "pro@customer.com";
    paid.auth_provider = "google";
    paid.product_key = "AVSC-1111-2222-3333";
    paid.plan_id = LicensePlanId::AV_SCAN_HARDWARE;
    paid.host_device_id = "HOST_TEST_A";
    paid.issued_utc_sec = t0;
    paid.subscription_paid_through_utc_sec = t0 + 365 * 86400;
    paid.lease_expires_utc_sec = LicenseManager::computeOfflineLeaseExpiry(t0, paid.subscription_paid_through_utc_sec, false);
    assert(paid.lease_expires_utc_sec == t0 + 24 * 3600);
    paid.registered_scanar_count = 3;
    paid.monthly_devices_limit = LicenseManager::computeMonthlyDeviceLimit(3);
    assert(paid.monthly_devices_limit == 5); // 3 base + 2 extra scanARs
    paid.signature_hex = LicenseManager::signLeasePayload(paid);

    std::string msg;
    assert(lm.applySignedServerLease(paid, msg, t0));
    assert(lm.checkSensorEntitlement(SensorOrigin::EXTERNAL_AV, "RoboSense Airy", t0 + 3600).allowed);

    // 3. After 24h offline -> lease expires and reverts to Free (preserving native + recorded access!)
    assert(!lm.checkSensorEntitlement(SensorOrigin::EXTERNAL_AV, "RoboSense Airy", t0 + 24 * 3600 + 5).allowed);
    assert(lm.checkSensorEntitlement(SensorOrigin::NATIVE, "iPad Rear Cam", t0 + 24 * 3600 + 5).allowed);
    assert(lm.checkSensorEntitlement(SensorOrigin::RECORDED, "Existing Scan", t0 + 24 * 3600 + 5).allowed);

    // 4. Tampered signature rejected
    paid.plan_id = LicensePlanId::AV_SLAM_OEM;
    assert(!lm.applySignedServerLease(paid, msg, t0));

    // 5. Clock rollback tamper detection
    lm.recordObservedUtcTime(t0 + 20000);
    lm.recordObservedUtcTime(t0 + 1000); // rolled back > 5 min
    assert(lm.isClockTampered());
    assert(!lm.checkSensorEntitlement(SensorOrigin::EXTERNAL_AV, "RoboSense Airy", t0 + 1000).allowed);

    // 6. Permanent Founder / Partner Complimentary Grant Key
    std::string founderKey = LicenseManager::generateSignedCompKey("FOUNDER", "CHRIS");
    assert(lm.activateProductKey(founderKey, "chris@artificialviz.com", "comp_grant", msg, t0));
    assert(lm.effectivePlan(t0 + 10LL * 365 * 86400) == LicensePlanId::AV_SCAN_COMP_UNLIMITED);
    assert(lm.checkSensorEntitlement(SensorOrigin::EXTERNAL_AV, "RoboSense Airy", t0 + 10LL * 365 * 86400).allowed);
    assert(lm.currentEntitlements(t0).av_slam_oem_sdk);

    std::printf("[PASS] AV Scan Commercial Licensing & Entitlement Test Suite OK | FounderKey=%s\n", founderKey.c_str());
    std::filesystem::remove_all(tmpDir, ec);
    return 0;
}
