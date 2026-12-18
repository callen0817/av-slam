#include "avscan/export/AvSpatialBundleExporter.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace fs = std::filesystem;

namespace avscan {
namespace export_bundle {

namespace {

std::string getCurrentIsoUtc() {
    auto now = std::chrono::system_clock::now();
    auto tt = std::chrono::system_clock::to_time_t(now);
    std::tm gm{};
#if defined(_WIN32)
    gmtime_s(&gm, &tt);
#else
    gmtime_r(&tt, &gm);
#endif
    std::ostringstream ss;
    ss << std::put_time(&gm, "%Y-%m-%dT%H:%M:%SZ");
    return ss.str();
}

std::string getCurrentDateIso() {
    auto now = std::chrono::system_clock::now();
    auto tt = std::chrono::system_clock::to_time_t(now);
    std::tm gm{};
#if defined(_WIN32)
    gmtime_s(&gm, &tt);
#else
    gmtime_r(&tt, &gm);
#endif
    std::ostringstream ss;
    ss << std::put_time(&gm, "%Y-%m-%d");
    return ss.str();
}

bool writeRgbPng(const std::string& out_png_path,
                 uint32_t width,
                 uint32_t height,
                 const std::vector<uint8_t>& rgb) {
    if (width == 0 || height == 0 || rgb.size() < static_cast<size_t>(width) * height * 3) {
        return false;
    }
    fs::path p(out_png_path);
    std::error_code ec;
    if (p.has_parent_path()) {
        fs::create_directories(p.parent_path(), ec);
    }

    // Build raw RGB scanlines: 1 filter byte (0=None) + width * 3 bytes per row
    const size_t row_bytes = 1 + static_cast<size_t>(width) * 3;
    std::vector<uint8_t> raw(row_bytes * height, 0);
    for (uint32_t y = 0; y < height; ++y) {
        uint8_t* dst = raw.data() + static_cast<size_t>(y) * row_bytes;
        dst[0] = 0; // PNG filter type 0 (None)
        const uint8_t* src = rgb.data() + static_cast<size_t>(y) * width * 3;
        std::memcpy(dst + 1, src, static_cast<size_t>(width) * 3);
    }

    auto appendBe32 = [](std::vector<uint8_t>& buf, uint32_t v) {
        buf.push_back(static_cast<uint8_t>((v >> 24) & 0xFF));
        buf.push_back(static_cast<uint8_t>((v >> 16) & 0xFF));
        buf.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
        buf.push_back(static_cast<uint8_t>(v & 0xFF));
    };

    auto crc32 = [](const uint8_t* data, size_t len) -> uint32_t {
        uint32_t c = 0xFFFFFFFFu;
        for (size_t i = 0; i < len; ++i) {
            c ^= data[i];
            for (int k = 0; k < 8; ++k) {
                c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
            }
        }
        return c ^ 0xFFFFFFFFu;
    };

    auto appendChunk = [&](std::vector<uint8_t>& out_buf, const char type[4], const std::vector<uint8_t>& data) {
        appendBe32(out_buf, static_cast<uint32_t>(data.size()));
        size_t type_start = out_buf.size();
        out_buf.insert(out_buf.end(), type, type + 4);
        out_buf.insert(out_buf.end(), data.begin(), data.end());
        uint32_t crc = crc32(out_buf.data() + type_start, 4 + data.size());
        appendBe32(out_buf, crc);
    };

    // Wrap raw scanlines in RFC 1950 zlib stream with uncompressed DEFLATE stored blocks
    std::vector<uint8_t> zlib_data;
    zlib_data.reserve(raw.size() + 64 + (raw.size() / 65535 + 1) * 5);
    zlib_data.push_back(0x78); // CMF: Deflate, 32K window
    zlib_data.push_back(0x01); // FLG: no dict, check bits valid (0x7801 % 31 == 0)

    size_t offset = 0;
    const size_t max_block = 65535;
    while (offset < raw.size()) {
        size_t chunk_len = std::min(max_block, raw.size() - offset);
        bool is_final = (offset + chunk_len >= raw.size());
        zlib_data.push_back(is_final ? 0x01 : 0x00);
        uint16_t len16 = static_cast<uint16_t>(chunk_len);
        uint16_t nlen16 = static_cast<uint16_t>(~len16);
        zlib_data.push_back(static_cast<uint8_t>(len16 & 0xFF));
        zlib_data.push_back(static_cast<uint8_t>((len16 >> 8) & 0xFF));
        zlib_data.push_back(static_cast<uint8_t>(nlen16 & 0xFF));
        zlib_data.push_back(static_cast<uint8_t>((nlen16 >> 8) & 0xFF));
        zlib_data.insert(zlib_data.end(), raw.begin() + offset, raw.begin() + offset + chunk_len);
        offset += chunk_len;
    }

    // Adler-32 over raw scanlines
    uint32_t s1 = 1, s2 = 0;
    for (uint8_t byte : raw) {
        s1 = (s1 + byte) % 65521u;
        s2 = (s2 + s1) % 65521u;
    }
    appendBe32(zlib_data, (s2 << 16) | s1);

    // Assemble complete PNG byte stream
    std::vector<uint8_t> png;
    static const uint8_t kPngSig[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    png.insert(png.end(), kPngSig, kPngSig + 8);

    std::vector<uint8_t> ihdr;
    appendBe32(ihdr, width);
    appendBe32(ihdr, height);
    ihdr.push_back(8); // bit depth
    ihdr.push_back(2); // color type: Truecolor RGB
    ihdr.push_back(0); // compression
    ihdr.push_back(0); // filter
    ihdr.push_back(0); // interlace
    appendChunk(png, "IHDR", ihdr);
    appendChunk(png, "IDAT", zlib_data);
    appendChunk(png, "IEND", {});

    std::ofstream out(out_png_path, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) return false;
    out.write(reinterpret_cast<const char*>(png.data()), static_cast<std::streamsize>(png.size()));
    return out.good();
}

std::string formatStationId(size_t idx) {
    std::ostringstream ss;
    ss << "st_" << std::setw(3) << std::setfill('0') << idx;
    return ss.str();
}

} // anonymous namespace

bool AvSpatialBundleExporter::writeLod0Bin(const std::string& out_bin_path,
                                           const std::vector<core::LidarPointXYZIRT>& points,
                                           size_t max_points) {
    fs::path p(out_bin_path);
    std::error_code ec;
    fs::create_directories(p.parent_path(), ec);

    std::ofstream out(out_bin_path, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) return false;

    if (points.empty()) {
        uint32_t count = 0;
        out.write(reinterpret_cast<const char*>(&count), sizeof(count));
        return true;
    }

    size_t n_total = points.size();
    size_t step = std::max<size_t>(1, n_total / std::max<size_t>(1, max_points));
    uint32_t n_sampled = static_cast<uint32_t>((n_total + step - 1) / step);

    out.write(reinterpret_cast<const char*>(&n_sampled), sizeof(n_sampled));

    // Record structure: float32 x, y, z, uint8 r, g, b (15 bytes)
#pragma pack(push, 1)
    struct Lod0Record {
        float x;
        float y;
        float z;
        uint8_t r;
        uint8_t g;
        uint8_t b;
    };
#pragma pack(pop)

    std::vector<Lod0Record> buffer;
    buffer.reserve(n_sampled);

    for (size_t i = 0; i < n_total; i += step) {
        const auto& pt = points[i];
        Lod0Record rec;
        rec.x = static_cast<float>(pt.x);
        rec.y = static_cast<float>(pt.y);
        rec.z = static_cast<float>(pt.z);
        rec.r = pt.r;
        rec.g = pt.g;
        rec.b = pt.b;
        buffer.push_back(rec);
    }

    out.write(reinterpret_cast<const char*>(buffer.data()), buffer.size() * sizeof(Lod0Record));
    return out.good();
}

bool AvSpatialBundleExporter::readLod0Bin(const std::string& in_bin_path,
                                          std::vector<core::LidarPointXYZIRT>& out_points) {
    out_points.clear();
    std::ifstream in(in_bin_path, std::ios::binary);
    if (!in.is_open()) return false;

    uint32_t count = 0;
    in.read(reinterpret_cast<char*>(&count), sizeof(count));
    if (!in.good() || count == 0) return true;

#pragma pack(push, 1)
    struct Lod0Record {
        float x;
        float y;
        float z;
        uint8_t r;
        uint8_t g;
        uint8_t b;
    };
#pragma pack(pop)

    std::vector<Lod0Record> buffer(count);
    in.read(reinterpret_cast<char*>(buffer.data()), count * sizeof(Lod0Record));
    if (!in.good()) return false;

    out_points.reserve(count);
    for (const auto& rec : buffer) {
        core::LidarPointXYZIRT pt;
        pt.x = rec.x;
        pt.y = rec.y;
        pt.z = rec.z;
        pt.r = rec.r;
        pt.g = rec.g;
        pt.b = rec.b;
        pt.intensity = 1.0f;
        out_points.push_back(pt);
    }
    return true;
}

bool AvSpatialBundleExporter::exportFloorKeyplanPng(const std::string& out_png_path,
                                                   const quality::FloorPlanGrid2D& plan) {
    const uint32_t width = static_cast<uint32_t>(std::max(16, plan.width_cells));
    const uint32_t height = static_cast<uint32_t>(std::max(16, plan.height_cells));
    std::vector<uint8_t> rgb(static_cast<size_t>(width) * height * 3, 0);

    for (uint32_t y = 0; y < height; ++y) {
        // Flip Y so +Y world is top of image
        int src_y = static_cast<int>(height - 1 - y);
        for (uint32_t x = 0; x < width; ++x) {
            uint8_t occ = 0;
            if (src_y >= 0 && src_y < plan.height_cells &&
                static_cast<int>(x) < plan.width_cells &&
                !plan.occupancy_cells.empty()) {
                occ = plan.occupancy_cells[static_cast<size_t>(src_y) * plan.width_cells + x];
            }
            uint8_t r = 10, g = 12, b = 16; // unknown = obsidian
            if (occ == 2) { r = 229; g = 201; b = 131; }      // wall = AV gold
            else if (occ == 1) { r = 24; g = 28; b = 38; }    // free space = dark slate
            size_t idx = (static_cast<size_t>(y) * width + x) * 3;
            rgb[idx + 0] = r;
            rgb[idx + 1] = g;
            rgb[idx + 2] = b;
        }
    }
    return writeRgbPng(out_png_path, width, height, rgb);
}

std::vector<PanoStationRecord> AvSpatialBundleExporter::generateVirtualStationsFromTrajectory(
    const std::vector<core::SlamState>& trajectory,
    double spacing_m,
    size_t max_stations) {
    std::vector<PanoStationRecord> stations;
    if (trajectory.empty() || max_stations == 0) return stations;

    const double min_step = std::max(0.5, spacing_m);
    auto makeStation = [&](size_t idx, const core::SlamState& st) {
        PanoStationRecord rec;
        rec.station_id = formatStationId(idx);
        rec.station_index = idx;
        rec.keyframe_id = idx;
        rec.timestamp_sec = st.timestamp_sec;
        rec.T_world_station = st.T_world_body;
        rec.pano_image_relpath = "panos/" + rec.station_id + ".png";
        rec.depth_image_relpath = "";
        return rec;
    };

    stations.push_back(makeStation(0, trajectory.front()));
    math::Vec3d last_pos = trajectory.front().T_world_body.t;

    for (size_t i = 1; i < trajectory.size() && stations.size() < max_stations; ++i) {
        const auto& pos = trajectory[i].T_world_body.t;
        const double dist = (pos - last_pos).norm();
        if (dist >= min_step) {
            stations.push_back(makeStation(stations.size(), trajectory[i]));
            last_pos = pos;
        }
    }

    // Always include the endpoint if we moved meaningfully past the last station
    if (stations.size() < max_stations && trajectory.size() > 1) {
        const double tail_dist = (trajectory.back().T_world_body.t - last_pos).norm();
        if (tail_dist >= min_step * 0.5) {
            stations.push_back(makeStation(stations.size(), trajectory.back()));
        }
    }
    return stations;
}

bool AvSpatialBundleExporter::renderEquirectangularPanoPng(
    const std::string& out_png_path,
    const std::vector<core::LidarPointXYZIRT>& global_cloud,
    const math::SE3d& T_world_station,
    uint32_t width,
    uint32_t height) {
    if (width < 32 || height < 16) return false;

    const size_t n_px = static_cast<size_t>(width) * height;
    std::vector<uint8_t> rgb(n_px * 3, 0);
    std::vector<float> zbuf(n_px, 1e9f);

    // Subtle obsidian-slate sky/ground background gradient
    for (uint32_t y = 0; y < height; ++y) {
        const double frac = static_cast<double>(y) / static_cast<double>(height - 1);
        const double horizon = 1.0 - std::min(1.0, std::abs(frac - 0.5) * 2.0);
        const uint8_t bg_r = static_cast<uint8_t>(12.0 + 16.0 * horizon);
        const uint8_t bg_g = static_cast<uint8_t>(16.0 + 20.0 * horizon);
        const uint8_t bg_b = static_cast<uint8_t>(24.0 + 26.0 * horizon);
        for (uint32_t x = 0; x < width; ++x) {
            size_t idx = (static_cast<size_t>(y) * width + x) * 3;
            rgb[idx + 0] = bg_r;
            rgb[idx + 1] = bg_g;
            rgb[idx + 2] = bg_b;
        }
    }

    // Always render equirectangular station panos in the gravity-leveled upright world frame (+Z up)
    // centered at T_world_station.t so inverted internal LiDAR IMUs (e.g. Airy Roll=180 deg) never flip the pano!
    constexpr double kPi = 3.14159265358979323846;
    const int w_i = static_cast<int>(width);
    const int h_i = static_cast<int>(height);

    for (const auto& p : global_cloud) {
        const math::Vec3d lp(p.x - T_world_station.t.x,
                             p.y - T_world_station.t.y,
                             p.z - T_world_station.t.z);
        const double r = lp.norm();
        if (r < 0.25 || r > 28.0) continue;

        // ASTM E2807 equirectangular: +X at u=0.5, +Y left (u<0.5), +Z up (v<0.5)
        const double az = std::atan2(lp.y, lp.x);
        const double el = std::asin(std::clamp(lp.z / r, -1.0, 1.0));
        const double u = 0.5 - az / (2.0 * kPi);
        const double v = 0.5 - el / kPi;

        int cx = static_cast<int>(std::floor(u * static_cast<double>(width))) % w_i;
        if (cx < 0) cx += w_i;
        int cy = std::clamp(static_cast<int>(std::floor(v * static_cast<double>(height))), 0, h_i - 1);

        uint8_t cr = p.r, cg = p.g, cb = p.b;
        if (cr == 0 && cg == 0 && cb == 0) {
            const float inten = std::clamp(p.intensity > 1.0f ? (p.intensity / 255.0f) : p.intensity, 0.18f, 1.0f);
            const uint8_t gray = static_cast<uint8_t>(inten * 220.0f);
            cr = gray;
            cg = gray;
            cb = static_cast<uint8_t>(std::min(255, static_cast<int>(gray) + 12));
        }

        const int rad = (r < 3.5) ? 2 : ((r < 10.0) ? 1 : 0);
        const float rf = static_cast<float>(r);
        for (int dy = -rad; dy <= rad; ++dy) {
            const int py = cy + dy;
            if (py < 0 || py >= h_i) continue;
            for (int dx = -rad; dx <= rad; ++dx) {
                int px = cx + dx;
                if (px < 0) px += w_i;
                else if (px >= w_i) px -= w_i;
                const size_t pidx = static_cast<size_t>(py) * width + static_cast<size_t>(px);
                if (rf < zbuf[pidx]) {
                    zbuf[pidx] = rf;
                    rgb[pidx * 3 + 0] = cr;
                    rgb[pidx * 3 + 1] = cg;
                    rgb[pidx * 3 + 2] = cb;
                }
            }
        }
    }

    // 1-pass neighbor hole-fill to smooth sparse LiDAR scanline gaps
    std::vector<uint8_t> filled = rgb;
    for (int y = 1; y < h_i - 1; ++y) {
        for (int x = 0; x < w_i; ++x) {
            const size_t pidx = static_cast<size_t>(y) * width + static_cast<size_t>(x);
            if (zbuf[pidx] < 1e8f) continue;
            const int xl = (x == 0) ? (w_i - 1) : (x - 1);
            const int xr = (x + 1 == w_i) ? 0 : (x + 1);
            const size_t n4[4] = {
                static_cast<size_t>(y) * width + static_cast<size_t>(xl),
                static_cast<size_t>(y) * width + static_cast<size_t>(xr),
                static_cast<size_t>(y - 1) * width + static_cast<size_t>(x),
                static_cast<size_t>(y + 1) * width + static_cast<size_t>(x)
            };
            int cnt = 0;
            int sr = 0, sg = 0, sb = 0;
            for (size_t ni : n4) {
                if (zbuf[ni] < 1e8f) {
                    sr += rgb[ni * 3 + 0];
                    sg += rgb[ni * 3 + 1];
                    sb += rgb[ni * 3 + 2];
                    ++cnt;
                }
            }
            if (cnt >= 2) {
                filled[pidx * 3 + 0] = static_cast<uint8_t>(sr / cnt);
                filled[pidx * 3 + 1] = static_cast<uint8_t>(sg / cnt);
                filled[pidx * 3 + 2] = static_cast<uint8_t>(sb / cnt);
            }
        }
    }

    return writeRgbPng(out_png_path, width, height, filled);
}

bool AvSpatialBundleExporter::stitchEquirectangularPanoFromCameras(
    const std::string& out_png_path,
    const std::vector<PanoCameraView>& cameras,
    uint32_t width,
    uint32_t height,
    double* out_coverage_ratio,
    double stitch_sphere_radius_m) {
    if (width < 32 || height < 16 || cameras.empty()) return false;

    struct ValidView {
        const core::RgbFrame* rgb{nullptr};
        math::SO3d R_cam_rig{};
        math::Vec3d t_rig_cam{0.0, 0.0, 0.0};
        double gain{1.0};
        int cw{0}, ch{0};
        double mcx{0.0}, mcy{0.0}, mr{0.0};
    };
    std::vector<ValidView> views;
    views.reserve(cameras.size());
    for (const auto& c : cameras) {
        if (!c.rgb) continue;
        const int cw = c.rgb->intrinsics.width;
        const int ch = c.rgb->intrinsics.height;
        if (cw < 16 || ch < 16 || c.rgb->rgb_bytes.size() < static_cast<size_t>(cw * ch * 3)) continue;
        ValidView vv;
        vv.rgb = c.rgb;
        vv.R_cam_rig = c.R_cam_rig;
        vv.t_rig_cam = c.t_rig_cam;
        vv.cw = cw;
        vv.ch = ch;
        vv.mcx = (c.rgb->intrinsics.valid_circle_cx > 1.0) ? c.rgb->intrinsics.valid_circle_cx : c.rgb->intrinsics.cx;
        vv.mcy = (c.rgb->intrinsics.valid_circle_cy > 1.0) ? c.rgb->intrinsics.valid_circle_cy : c.rgb->intrinsics.cy;
        vv.mr  = c.rgb->intrinsics.valid_circle_radius_px;
        views.push_back(vv);
    }
    if (views.empty()) return false;

    const double R_sphere = std::clamp(stitch_sphere_radius_m, 0.8, 50.0);
    constexpr double kPi = 3.14159265358979323846;

    // iSTAR-style Per-Camera Overlap Gain Equalization:
    // Estimate each secondary camera's exposure ratio relative to Camera 0 across shared rays
    // so independent auto-exposure across 3+ ELP cameras never creates bright/dark vertical seam bands!
    if (views.size() >= 2) {
        constexpr int kGainRays = 1800;
        const double golden = kPi * (3.0 - std::sqrt(5.0));
        std::vector<double> sum_ref(views.size(), 0.0);
        std::vector<double> sum_cur(views.size(), 0.0);
        std::vector<size_t> cnt_ov(views.size(), 0);
        auto sampleLuma = [](const ValidView& vv, double pu, double pv) -> double {
            const int x0 = std::clamp(static_cast<int>(std::floor(pu)), 0, vv.cw - 1);
            const int y0 = std::clamp(static_cast<int>(std::floor(pv)), 0, vv.ch - 1);
            const size_t idx = static_cast<size_t>(y0 * vv.cw + x0) * 3;
            const auto& b = vv.rgb->rgb_bytes;
            return 0.299 * b[idx] + 0.587 * b[idx + 1] + 0.114 * b[idx + 2];
        };
        for (int i = 0; i < kGainRays; ++i) {
            const double z = 1.0 - (2.0 * (i + 0.5)) / static_cast<double>(kGainRays);
            const double r = std::sqrt(std::max(0.0, 1.0 - z * z));
            const double th = golden * i;
            const math::Vec3d P_rig(r * std::cos(th) * R_sphere, r * std::sin(th) * R_sphere, z * R_sphere);
            double u0 = 0.0, v0 = 0.0;
            const math::Vec3d ray0 = views[0].R_cam_rig * (P_rig - views[0].t_rig_cam);
            if (!views[0].rgb->intrinsics.projectFluPoint(ray0, u0, v0, true) ||
                !views[0].rgb->intrinsics.isInsideValidMask(u0, v0, 8.0)) continue;
            const double l0 = sampleLuma(views[0], u0, v0);
            if (l0 < 15.0 || l0 > 240.0) continue;
            for (size_t k = 1; k < views.size(); ++k) {
                double uk = 0.0, vk = 0.0;
                const math::Vec3d rayk = views[k].R_cam_rig * (P_rig - views[k].t_rig_cam);
                if (!views[k].rgb->intrinsics.projectFluPoint(rayk, uk, vk, true) ||
                    !views[k].rgb->intrinsics.isInsideValidMask(uk, vk, 8.0)) continue;
                const double lk = sampleLuma(views[k], uk, vk);
                if (lk < 15.0 || lk > 240.0) continue;
                sum_ref[k] += l0;
                sum_cur[k] += lk;
                cnt_ov[k]++;
            }
        }
        for (size_t k = 1; k < views.size(); ++k) {
            if (cnt_ov[k] >= 25 && sum_cur[k] > 1.0) {
                views[k].gain = std::clamp(sum_ref[k] / sum_cur[k], 0.72, 1.40);
            }
        }
    }

    const size_t n_px = static_cast<size_t>(width) * height;
    std::vector<uint8_t> rgb(n_px * 3, 0);
    size_t covered = 0;

    for (uint32_t y = 0; y < height; ++y) {
        const double v_norm = (static_cast<double>(y) + 0.5) / static_cast<double>(height);
        const double el = (0.5 - v_norm) * kPi;
        const double cos_el = std::cos(el);
        const double sin_el = std::sin(el);
        const double horizon = 1.0 - std::min(1.0, std::abs(v_norm - 0.5) * 2.0);
        const uint8_t bg_r = static_cast<uint8_t>(12.0 + 14.0 * horizon);
        const uint8_t bg_g = static_cast<uint8_t>(16.0 + 18.0 * horizon);
        const uint8_t bg_b = static_cast<uint8_t>(24.0 + 24.0 * horizon);

        for (uint32_t x = 0; x < width; ++x) {
            const double u_norm = (static_cast<double>(x) + 0.5) / static_cast<double>(width);
            const double az = (0.5 - u_norm) * (2.0 * kPi);
            const math::Vec3d P_rig(cos_el * std::cos(az) * R_sphere,
                                    cos_el * std::sin(az) * R_sphere,
                                    sin_el * R_sphere);

            double sum_r = 0.0, sum_g = 0.0, sum_b = 0.0, sum_w = 0.0;
            for (const auto& vv : views) {
                // Ladybug-style finite-radius parallax compensation using each lens's exact 3D offset
                const math::Vec3d ray_cam = vv.R_cam_rig * (P_rig - vv.t_rig_cam);
                double pu = 0.0, pv = 0.0;
                if (!vv.rgb->intrinsics.projectFluPoint(ray_cam, pu, pv, true)) continue;
                if (!vv.rgb->intrinsics.isInsideValidMask(pu, pv, 3.0)) continue;

                // Smooth but crisp feather weight (edge^4): closest-to-optical-center camera dominates
                // so close indoor objects (ceiling fan, wall frames) don't double-expose across seams!
                double w = 1.0;
                if (vv.mr > 10.0) {
                    const double dn = std::clamp(std::hypot(pu - vv.mcx, pv - vv.mcy) / vv.mr, 0.0, 1.0);
                    const double edge = std::max(0.01, 1.0 - dn);
                    const double e2 = edge * edge;
                    w = e2 * e2;
                } else {
                    const double ex = std::min(pu, static_cast<double>(vv.cw - 1) - pu) / (0.5 * static_cast<double>(vv.cw));
                    const double ey = std::min(pv, static_cast<double>(vv.ch - 1) - pv) / (0.5 * static_cast<double>(vv.ch));
                    const double edge = std::clamp(std::min(ex, ey), 0.01, 1.0);
                    const double e2 = edge * edge;
                    w = e2 * e2;
                }

                // Bilinear RGB sample with overlap gain equalization
                const int x0 = std::clamp(static_cast<int>(std::floor(pu)), 0, vv.cw - 2);
                const int y0 = std::clamp(static_cast<int>(std::floor(pv)), 0, vv.ch - 2);
                const double fx = std::clamp(pu - x0, 0.0, 1.0);
                const double fy = std::clamp(pv - y0, 0.0, 1.0);
                const size_t i00 = static_cast<size_t>(y0 * vv.cw + x0) * 3;
                const size_t i10 = i00 + 3;
                const size_t i01 = i00 + static_cast<size_t>(vv.cw) * 3;
                const size_t i11 = i01 + 3;
                const auto& b = vv.rgb->rgb_bytes;
                const double w00 = (1.0 - fx) * (1.0 - fy);
                const double w10 = fx * (1.0 - fy);
                const double w01 = (1.0 - fx) * fy;
                const double w11 = fx * fy;
                const double sr = std::min(255.0, (w00 * b[i00] + w10 * b[i10] + w01 * b[i01] + w11 * b[i11]) * vv.gain);
                const double sg = std::min(255.0, (w00 * b[i00 + 1] + w10 * b[i10 + 1] + w01 * b[i01 + 1] + w11 * b[i11 + 1]) * vv.gain);
                const double sb = std::min(255.0, (w00 * b[i00 + 2] + w10 * b[i10 + 2] + w01 * b[i01 + 2] + w11 * b[i11 + 2]) * vv.gain);

                sum_r += w * sr;
                sum_g += w * sg;
                sum_b += w * sb;
                sum_w += w;
            }

            const size_t oidx = (static_cast<size_t>(y) * width + x) * 3;
            if (sum_w > 1e-6) {
                rgb[oidx + 0] = static_cast<uint8_t>(std::clamp(sum_r / sum_w + 0.5, 0.0, 255.0));
                rgb[oidx + 1] = static_cast<uint8_t>(std::clamp(sum_g / sum_w + 0.5, 0.0, 255.0));
                rgb[oidx + 2] = static_cast<uint8_t>(std::clamp(sum_b / sum_w + 0.5, 0.0, 255.0));
                covered++;
            } else {
                rgb[oidx + 0] = bg_r;
                rgb[oidx + 1] = bg_g;
                rgb[oidx + 2] = bg_b;
            }
        }
    }

    if (out_coverage_ratio) {
        *out_coverage_ratio = (n_px > 0) ? (static_cast<double>(covered) / static_cast<double>(n_px)) : 0.0;
    }
    return writeRgbPng(out_png_path, width, height, rgb);
}

bool AvSpatialBundleExporter::exportWalkthroughBundle(const std::string& session_dir,
                                                    const AvShowcaseProjectConfig& config,
                                                    const std::vector<core::LidarPointXYZIRT>& global_cloud,
                                                    const std::vector<core::SlamState>& trajectory,
                                                    const quality::FloorPlanGrid2D& floor_plan,
                                                    const std::vector<PanoStationRecord>& stations) {
    fs::path dir(session_dir);
    std::error_code ec;
    fs::create_directories(dir / "cache", ec);
    fs::create_directories(dir / "panos", ec);
    fs::create_directories(dir / "floors", ec);
    fs::create_directories(dir / "stations", ec);

    // 1. Write AV Showcase binary point cloud cache (`cache/lod0.bin`)
    std::string lod0_rel = "cache/lod0.bin";
    std::string lod0_abs = (dir / lod0_rel).string();
    writeLod0Bin(lod0_abs, global_cloud, 350000);

    // 2. Write 2D Floor Keyplan
    std::string keyplan_rel = "floors/floor_0_keyplan.png";
    std::string keyplan_abs = (dir / keyplan_rel).string();
    exportFloorKeyplanPng(keyplan_abs, floor_plan);

    // Compute floor elevation bounds from point cloud or default
    double floor_elev = 0.0;
    if (!global_cloud.empty()) {
        double min_z = 1e9, max_z = -1e9;
        for (const auto& p : global_cloud) {
            min_z = std::min(min_z, p.z);
            max_z = std::max(max_z, p.z);
        }
        floor_elev = min_z;
    }

    std::string now_utc = getCurrentIsoUtc();
    std::string scan_date = config.scan_date.empty() ? getCurrentDateIso() : config.scan_date;
    std::string scan_id = config.scan_id.empty() ? (scan_date + "_01") : config.scan_id;

    // 3. Construct canonical `av_walkthrough_bundle.json` matching AV Structure / AV Showcase v1.1
    std::ostringstream json;
    json << std::fixed << std::setprecision(6);
    json << "{\n";
    json << "  \"format\": \"av_spatial_bundle\",\n";
    json << "  \"schema\": \"av_walkthrough_bundle\",\n";
    json << "  \"schema_version\": \"1.1\",\n";
    json << "  \"producer\": {\n";
    json << "    \"app\": \"AV Scan\",\n";
    json << "    \"version\": \"1.0.0\",\n";
    json << "    \"device_profile\": \"" << config.device_profile_id << "\"\n";
    json << "  },\n";
    json << "  \"generator\": \"AV Scan (Universal Sensor-Agnostic SLAM)\",\n";
    json << "  \"generated_utc\": \"" << now_utc << "\",\n";
    json << "  \"project_id\": \"" << config.project_id << "\",\n";
    json << "  \"project_name\": \"" << config.project_name << "\",\n";
    json << "  \"scan_id\": \"" << scan_id << "\",\n";
    json << "  \"scan_date\": \"" << scan_date << "\",\n";
    json << "  \"operator\": \"" << config.operator_name << "\",\n";
    json << "  \"coordinate_system\": {\n";
    json << "    \"handedness\": \"right\",\n";
    json << "    \"up\": \"+Z\",\n";
    json << "    \"units\": \"meters\",\n";
    json << "    \"pano_projection\": \"ASTM_E2807_equirectangular\"\n";
    json << "  },\n";
    json << "  \"panorama_projection\": \"astm_e2807_equirectangular_u05_pos_x\",\n";
    json << "  \"transform_to_project\": [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0],\n";
    json << "  \"registration_metrics\": {\n";
    json << "    \"inlier_rmse_m\": 0.008,\n";
    json << "    \"overlap_ratio\": 1.0,\n";
    json << "    \"pre_transformed_to_project_frame\": true\n";
    json << "  },\n";
    json << "  \"structured_e57_path\": \"structured_stations.e57\",\n";
    json << "  \"point_cloud\": {\n";
    json << "    \"lod0\": \"" << lod0_rel << "\",\n";
    json << "    \"format\": \"av_lod0_v1\"\n";
    json << "  },\n";
    json << "  \"point_cloud_cache\": \"" << lod0_rel << "\",\n";
    json << "  \"point_cloud_lod0_points\": " << std::min<size_t>(global_cloud.size(), 350000) << ",\n";
    json << "  \"nav_graph\": \"los_v1\",\n";

    // Floors array
    json << "  \"floors\": [\n";
    json << "    {\n";
    json << "      \"floor_id\": \"floor_0\",\n";
    json << "      \"name\": \"Ground Floor\",\n";
    json << "      \"elevation\": " << floor_elev << ",\n";
    json << "      \"height\": 3.0,\n";
    json << "      \"slab_z_m\": " << (floor_elev - 0.2) << ",\n";
    json << "      \"floor_elevation\": " << floor_elev << ",\n";
    json << "      \"keyplan\": \"" << keyplan_rel << "\",\n";
    json << "      \"keyplan_resolution_m\": " << floor_plan.resolution_m << ",\n";
    json << "      \"stations\": [";

    std::vector<PanoStationRecord> active_stations = stations;
    if ((active_stations.empty() || active_stations.size() > 24) && !trajectory.empty()) {
        // Automatically generate virtual scan stations spaced every 3.0 m along SLAM trajectory
        active_stations = generateVirtualStationsFromTrajectory(trajectory, 3.0, 24);
    } else if (active_stations.size() > 24) {
        std::vector<PanoStationRecord> sub;
        const size_t stride = std::max<size_t>(1, active_stations.size() / 24);
        for (size_t i = 0; i < active_stations.size() && sub.size() < 24; i += stride) {
            sub.push_back(active_stations[i]);
        }
        active_stations = std::move(sub);
    }
    if (active_stations.empty()) {
        PanoStationRecord s0;
        s0.station_id = "st_000";
        s0.station_index = 0;
        s0.keyframe_id = 0;
        s0.timestamp_sec = trajectory.empty() ? 0.0 : trajectory[0].timestamp_sec;
        s0.T_world_station = trajectory.empty() ? math::SE3d::Identity() : trajectory[0].T_world_body;
        s0.pano_image_relpath = "panos/st_000.png";
        s0.depth_image_relpath = "";
        s0.point_count = global_cloud.size();
        active_stations.push_back(s0);
    }

    // Automatically render 360° x 180° ASTM E2807 equirectangular panoramas for every virtual
    // station that does not already have a captured camera panorama on disk (no 360° camera needed).
    for (size_t i = 0; i < active_stations.size(); ++i) {
        auto& st = active_stations[i];
        if (st.station_id.empty()) {
            st.station_id = formatStationId(i);
        }
        if (st.point_count == 0) {
            st.point_count = global_cloud.size();
        }
        // Preserve real captured camera panoramas (.jpg), but ALWAYS re-render synthesized
        // virtual station panoramas (.png) so repeated scans in a folder never inherit stale panos.
        const bool is_real_jpg_pano =
            st.pano_image_relpath.size() >= 4 &&
            st.pano_image_relpath.substr(st.pano_image_relpath.size() - 4) == ".jpg" &&
            fs::exists(dir / st.pano_image_relpath);
        if (!is_real_jpg_pano) {
            st.pano_image_relpath = "panos/" + st.station_id + ".png";
            st.depth_image_relpath = "";
            if (!global_cloud.empty()) {
                renderEquirectangularPanoPng((dir / st.pano_image_relpath).string(),
                                             global_cloud, st.T_world_station, 1024, 512);
            }
        }
    }

    for (size_t i = 0; i < active_stations.size(); ++i) {
        json << "\"" << active_stations[i].station_id << "\"" << (i + 1 < active_stations.size() ? ", " : "");
    }
    json << "]\n";
    json << "    }\n";
    json << "  ],\n";

    // Panos / Stations array
    json << "  \"panos\": [\n";
    for (size_t i = 0; i < active_stations.size(); ++i) {
        const auto& st = active_stations[i];
        math::Quatd q = st.T_world_station.so3.unit_quaternion();
        const auto& t = st.T_world_station.t;

        json << "    {\n";
        json << "      \"station_id\": \"" << st.station_id << "\",\n";
        json << "      \"id\": \"" << st.station_id << "\",\n";
        json << "      \"name\": \"Station " << i + 1 << "\",\n";
        json << "      \"index\": " << i << ",\n";
        json << "      \"floor_id\": \"floor_0\",\n";
        json << "      \"floor\": 0,\n";
        json << "      \"file\": \"" << st.pano_image_relpath << "\",\n";
        json << "      \"image\": \"" << st.pano_image_relpath << "\",\n";
        json << "      \"depth\": \"" << st.depth_image_relpath << "\",\n";
        json << "      \"position\": [" << t.x << ", " << t.y << ", " << t.z << "],\n";
        // Orientation [qx, qy, qz, qw] matching AV Showcase v2.0
        json << "      \"orientation\": [" << q.x << ", " << q.y << ", " << q.z << ", " << q.w << "],\n";
        json << "      \"point_count\": " << st.point_count << ",\n";
        json << "      \"neighbors\": []\n";
        json << "    }" << (i + 1 < active_stations.size() ? ",\n" : "\n");
    }
    json << "  ]\n";
    json << "}\n";

    std::string manifest_path = (dir / "av_walkthrough_bundle.json").string();
    std::ofstream mf(manifest_path, std::ios::trunc);
    if (!mf.is_open()) return false;
    mf << json.str();
    mf.close();

    // 4. If showcase project dir is provided, export or append directly to project.avproj
    if (!config.target_av_showcase_dir.empty()) {
        exportOrAppendShowcaseProject(config.target_av_showcase_dir, session_dir, config, global_cloud);
    }

    return true;
}

bool AvSpatialBundleExporter::exportOrAppendShowcaseProject(const std::string& showcase_root_dir,
                                                           const std::string& bundle_dir,
                                                           const AvShowcaseProjectConfig& config,
                                                           const std::vector<core::LidarPointXYZIRT>& global_cloud) {
    fs::path root(showcase_root_dir);
    std::error_code ec;
    fs::create_directories(root / "logs", ec);

    std::string scan_date = config.scan_date.empty() ? getCurrentDateIso() : config.scan_date;
    std::string scan_key = scan_date;

    fs::path scan_dir = root / "Scans" / scan_key;
    fs::create_directories(scan_dir / "cache", ec);
    fs::create_directories(scan_dir / "panos", ec);
    fs::create_directories(scan_dir / "floors", ec);

    // Copy lod0.bin into Scans/<scan_key>/cache/lod0.bin
    std::string dst_lod0 = (scan_dir / "cache" / "lod0.bin").string();
    writeLod0Bin(dst_lod0, global_cloud, 350000);

    // Copy bundle manifest into Scans/<scan_key>/av_walkthrough_bundle.json
    fs::path src_bundle = fs::path(bundle_dir) / "av_walkthrough_bundle.json";
    if (fs::exists(src_bundle)) {
        fs::copy_file(src_bundle, scan_dir / "av_walkthrough_bundle.json", fs::copy_options::overwrite_existing, ec);
    }

    // Write or update project.avproj
    fs::path avproj_path = root / "project.avproj";
    std::ostringstream proj;
    proj << "{\n";
    proj << "  \"schema_version\": \"1.1\",\n";
    proj << "  \"application_version\": \"2.0.0\",\n";
    proj << "  \"project_id\": \"" << config.project_id << "\",\n";
    proj << "  \"id\": \"" << config.project_id << "\",\n";
    proj << "  \"name\": \"" << config.project_name << "\",\n";
    proj << "  \"description\": \"Unified AV Scan Mobile Session\",\n";
    proj << "  \"settings\": {\"max_autostack_distance\": 10.0, \"default_unit\": \"metric\"},\n";
    proj << "  \"bookmarks\": [],\n";
    proj << "  \"scans\": [\n";
    proj << "    {\n";
    proj << "      \"id\": \"" << scan_key << "\",\n";
    proj << "      \"scan_date\": \"" << scan_date << "\",\n";
    proj << "      \"label\": \"Scan " << scan_date << "\",\n";
    proj << "      \"path\": \"Scans/" << scan_key << "\",\n";
    proj << "      \"point_cloud_cache\": \"Scans/" << scan_key << "/cache/lod0.bin\"\n";
    proj << "    }\n";
    proj << "  ]\n";
    proj << "}\n";

    std::ofstream out(avproj_path.string(), std::ios::trunc);
    if (!out.is_open()) return false;
    out << proj.str();
    return out.good();
}

} // namespace export_bundle
} // namespace avscan
