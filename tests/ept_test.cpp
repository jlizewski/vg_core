#include "vg_core/ept.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <lazperf/writers.hpp>
#include <sstream>
#include <string>
#include <vector>

#include "vg_core/geo_reference.hpp"
#include "vg_core/public_data.hpp"

namespace fs = std::filesystem;

namespace {

constexpr double kLat0 = 40.5;
constexpr double kLon0 = -79.8;

fs::path temp_dir(const std::string& name) {
  const auto dir = fs::temp_directory_path() / ("vg_ept_" + name);
  fs::remove_all(dir);
  fs::create_directories(dir / "ept-data");
  return dir;
}

void write_ept_json(const fs::path& dir, const std::string& srs = "\"3857\"",
                    const std::string& type = "laszip") {
  std::ofstream(dir / "ept.json") << R"({"bounds": [-8900000, 4900000, 0, -8800000, 5000000, 1000],
    "dataType": ")" << type << R"(", "hierarchyType": "json", "points": 10, "span": 128,
    "srs": {"authority": "EPSG", "horizontal": )"
                                  << srs << R"(}, "version": "1.1.0"})";
}

struct Return {
  double east, north;  // m from the anchor.
  double z;
  int cls;
  int ret = 1, rets = 1;
  bool withheld = false;
};

// Meters per degree east and north at the anchor, from enu_offset itself.
Eigen::Vector2d meters_per_degree() {
  const Eigen::Vector3d e = vg::enu_offset(kLat0 + 1e-4, kLon0 + 1e-4, 0.0, kLat0, kLon0, 0.0);
  return {e.x() / 1e-4, e.y() / 1e-4};
}

// A LAZ node of returns placed in meters around the anchor (their latitude
// and longitude, then web Mercator, as 3DEP's are), in point format 6 (LAS
// 1.4, as 3DEP's EPT) or 3.
void write_node(const fs::path& path, const std::vector<Return>& returns, int format) {
  double cx = 0, cy = 0;
  vg::wgs84_to_mercator(kLat0, kLon0, cx, cy);
  lazperf::writer::named_file::config c(lazperf::vector3(0.01, 0.01, 0.01),
                                        lazperf::vector3(cx, cy, 0.0));
  c.pdrf = format;
  c.minor_version = format >= 6 ? 4 : 2;
  lazperf::writer::named_file out(path.string(), c);
  const Eigen::Vector2d m = meters_per_degree();
  std::vector<char> rec(format >= 6 ? 30 : 34, 0);
  for (const Return& r : returns) {
    std::fill(rec.begin(), rec.end(), 0);
    double mx = 0, my = 0;
    vg::wgs84_to_mercator(kLat0 + r.north / m.y(), kLon0 + r.east / m.x(), mx, my);
    const std::int32_t x = static_cast<std::int32_t>(std::lround((mx - cx) / 0.01));
    const std::int32_t y = static_cast<std::int32_t>(std::lround((my - cy) / 0.01));
    const std::int32_t z = static_cast<std::int32_t>(std::lround(r.z / 0.01));
    std::memcpy(rec.data(), &x, 4);
    std::memcpy(rec.data() + 4, &y, 4);
    std::memcpy(rec.data() + 8, &z, 4);
    if (format >= 6) {
      rec[14] = static_cast<char>((r.ret & 0x0F) | ((r.rets & 0x0F) << 4));
      rec[15] = static_cast<char>(r.withheld ? 0x04 : 0);
      rec[16] = static_cast<char>(r.cls);
    } else {
      rec[14] = static_cast<char>((r.ret & 0x07) | ((r.rets & 0x07) << 3));
      rec[15] = static_cast<char>((r.cls & 0x1F) | (r.withheld ? 0x80 : 0));
    }
    out.writePoint(rec.data());
  }
  out.close();
}

}  // namespace

TEST(Ept, MercatorRoundTrips) {
  double x = 0, y = 0, lat = 0, lon = 0;
  vg::wgs84_to_mercator(40.49840143, -79.82224364, x, y);
  EXPECT_NEAR(x, -8885771.5, 0.1);  // R * longitude in radians.
  EXPECT_NEAR(y, 4938635.2, 0.1);
  vg::mercator_to_wgs84(x, y, lat, lon);
  EXPECT_NEAR(lat, 40.49840143, 1e-9);
  EXPECT_NEAR(lon, -79.82224364, 1e-9);
}

TEST(Ept, ReadsTheReturnsAroundTheAnchorFromEveryNode) {
  const auto dir = temp_dir("read");
  write_ept_json(dir);
  write_node(dir / "ept-data" / "0-0-0-0.laz",
             {{0, 0, 300.0, 2},
              {10, -5, 305.5, 6, 1, 2},
              {-20, 20, 301.0, 2},
              {80, 0, 300.0, 2},              // Outside the square.
              {0, 5, 400.0, 7},               // Noise.
              {5, 5, 300.0, 2, 1, 1, true}},  // Withheld.
             6);
  write_node(dir / "ept-data" / "1-0-0-0.laz", {{3, 4, 309.0, 5, 2, 3}, {0, 5, 380.0, 18}}, 3);

  const auto info = vg::read_ept_info(dir);
  EXPECT_EQ(info.horizontal_srs, "3857");
  EXPECT_EQ(info.span, 128);

  const auto pts = vg::read_ept_points(dir, kLat0, kLon0, 30.0);
  ASSERT_EQ(pts.size(), 4u);
  // Sorted by node: 0-0-0-0's three, then 1-0-0-0's.
  const auto at = [](const vg::LidarPoint& p) {
    return vg::enu_offset(p.latitude, p.longitude, 0.0, kLat0, kLon0, 0.0);
  };
  EXPECT_NEAR(at(pts[0]).norm(), 0.0, 0.02);
  EXPECT_NEAR(at(pts[1]).x(), 10.0, 0.02);
  EXPECT_NEAR(at(pts[1]).y(), -5.0, 0.02);
  EXPECT_NEAR(pts[1].z, 305.5f, 0.01f);
  EXPECT_EQ(pts[1].classification, 6);
  EXPECT_EQ(pts[1].returns, 2);
  EXPECT_NEAR(at(pts[2]).x(), -20.0, 0.02);
  EXPECT_EQ(pts[3].classification, 5);  // Format 3's layout.
  EXPECT_EQ(pts[3].return_number, 2);
  EXPECT_EQ(pts[3].returns, 3);
}

TEST(Ept, RefusesWhatItCantRead) {
  const auto dir = temp_dir("refuse");
  write_ept_json(dir, "\"26917\"");
  EXPECT_THROW(vg::read_ept_info(dir), std::runtime_error);
  write_ept_json(dir, "3857", "binary");
  EXPECT_THROW(vg::read_ept_info(dir), std::runtime_error);
  write_ept_json(dir, "3857");  // A number works as well as a string.
  EXPECT_NO_THROW(vg::read_ept_info(dir));
  EXPECT_THROW(vg::read_ept_points(dir, kLat0, kLon0, 30.0), std::runtime_error);  // No nodes.
  std::ofstream(dir / "ept-data" / "0-0-0-0.laz") << "not a laz file";
  EXPECT_THROW(vg::read_ept_points(dir, kLat0, kLon0, 30.0), std::runtime_error);
  EXPECT_THROW(vg::read_ept_info(dir / "missing"), std::runtime_error);
}

TEST(Ept, SeedsASiteFromAFetchedDataset) {
  // Flat ground at 300 m, a flat-roofed 10 x 8 m building 5 m tall south of
  // the anchor (a footprint for it), split over two nodes as EPT would.
  const auto dir = temp_dir("seed");
  write_ept_json(dir);
  std::vector<Return> coarse, fine;
  for (double y = -40; y < 40; y += 0.5) {
    for (double x = -40; x < 40; x += 0.5) {
      const bool roof = x > -5 && x < 5 && y > -12 && y < -4;
      ((static_cast<int>(x * 2 + y * 2) % 7 == 0) ? coarse : fine)
          .push_back({x + (roof ? 0.25 : 0.0), y + (roof ? 0.25 : 0.0), roof ? 305.0 : 300.0,
                      roof ? 6 : 2});
    }
  }
  write_node(dir / "ept-data" / "0-0-0-0.laz", coarse, 6);
  write_node(dir / "ept-data" / "1-0-0-0.laz", fine, 6);
  {
    const Eigen::Vector2d m = meters_per_degree();
    std::ofstream f(dir / "fp.geojson");
    f << std::setprecision(12)
      << R"({"type": "FeatureCollection", "features": [{"type": "Feature", "properties": {"BUILD_ID": 9}, "geometry": {"type": "Polygon", "coordinates": [[)";
    const double ring[][2] = {{-5, -12}, {5, -12}, {5, -4}, {-5, -4}, {-5, -12}};
    for (int i = 0; i < 5; ++i) {
      f << (i ? "," : "") << "[" << kLon0 + ring[i][0] / m.x() << "," << kLat0 + ring[i][1] / m.y()
        << "]";
    }
    f << "]]}}]}";
  }
  vg::PublicSeedInput input;
  input.latitude = kLat0;
  input.longitude = kLon0;
  input.lidar = dir;
  input.footprints = dir / "fp.geojson";
  vg::PublicSeedConfig config;
  config.half_size = 25.0;
  std::ostringstream log;
  const auto layers = vg::seed_site(dir / "site", input, config, log);
  EXPECT_NE(log.str().find("from EPT"), std::string::npos) << log.str();
  ASSERT_EQ(layers.buildings.size(), 1u);
  EXPECT_TRUE(layers.buildings[0].house);
  EXPECT_NEAR(layers.buildings[0].ridge, 5.0, 0.2);
  EXPECT_NEAR(layers.anchor.ground_height, 300.0, 0.05);
  // The crop to the square (25 m and a meter) is what's kept.
  const auto kept = vg::load_lidar_points(dir / "site" / vg::site_file::kPublic /
                                          vg::public_file::kInput / vg::public_file::kInputLidar);
  EXPECT_LT(kept.size(), coarse.size() + fine.size());
  for (const auto& p : kept) {
    const auto e = vg::enu_offset(p.latitude, p.longitude, 0.0, kLat0, kLon0, 0.0);
    EXPECT_LE(std::abs(e.x()), 26.0);
    EXPECT_LE(std::abs(e.y()), 26.0);
  }
}
