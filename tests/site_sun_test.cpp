#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <vector>

#include <Eigen/Geometry>

#include "vg_core/height_map_io.hpp"
#include "vg_core/site.hpp"
#include "vg_core/sun_map.hpp"

namespace fs = std::filesystem;

namespace {

constexpr double kPi = 3.14159265358979323846;

vg::HeightMap flat(int n, double cell, double z, Eigen::Vector2d origin) {
  vg::HeightMap m;
  m.cell_size = cell;
  m.width = m.height = n;
  m.origin = origin;
  m.heights.assign(static_cast<std::size_t>(n * n), static_cast<float>(z));
  return m;
}

TEST(SkyView, OpenGroundSeesTheWholeSkyAndARoofHidesIt) {
  const auto ground = flat(4, 0.1, 0.0, {0.0, 0.0});
  const auto open = vg::compute_sky_view(ground, {}, 0.1);
  for (const float v : open.heights) EXPECT_NEAR(v, 1.0, 1e-6);
  // A wide roof 1 m up, 20 m across: almost no sky.
  std::vector<Eigen::Vector3i> roof;
  for (int x = -100; x < 100; ++x) {
    for (int y = -100; y < 100; ++y) roof.emplace_back(x, y, 10);
  }
  const auto covered = vg::compute_sky_view(ground, roof, 0.1);
  for (const float v : covered.heights) EXPECT_LT(v, 0.1);
}

class SiteSunTest : public ::testing::Test {
 protected:
  void SetUp() override {
    root_ = fs::temp_directory_path() /
            ("vg_site_sun_test_" +
             std::string(::testing::UnitTest::GetInstance()->current_test_info()->name()));
    fs::remove_all(root_);
    fs::create_directories(root_ / "walks" / "w");
    // A walk whose world's x points east (bearing 90), placed in the site
    // turned 90 degrees (the site's x points north) and shifted (100, 0).
    std::ofstream(root_ / "walks" / "w" / "manifest.json")
        << "{\n  \"session\": \"recording-20261205-101641.vgcap.mcap\",\n"
           "  \"geo_reference\": {\"latitude\": 40.5, \"longitude\": -79.8, \"altitude_m\": 300, "
           "\"x_axis_bearing_deg\": 90, \"bearing_sigma_deg\": 2},\n}\n";
    std::ofstream(root_ / "site.csv")
        << "package,recorded,yaw_deg,x,y,z,used_gps,peak,rival_ratio,overlap,inliers_10cm,"
           "inliers_30cm,median_m\nwalks/w,20261205-101641,90,100,0,0,,,,,,,\n";
  }
  void TearDown() override { fs::remove_all(root_); }
  std::ostringstream log_;
  fs::path root_;
};

TEST_F(SiteSunTest, PlacesTheSiteOnTheEarthThroughItsWalk) {
  const vg::Site site(root_);
  const auto geo = vg::site_geo_reference(root_, site.visits());
  ASSERT_TRUE(geo.has_value());
  // world = Rz(-90)(site - t): the site's x is the walk's -y, south
  // (heading -90 degrees from east).
  EXPECT_NEAR(geo->heading, -kPi / 2.0, 1e-9);
  // The site's origin: world = Rz(-90)((0, 0) - (100, 0)) = (0, 100): 100 m
  // north of the walk's origin (its x is east, its y north).
  EXPECT_NEAR((geo->latitude - 40.5) * 111'320.0, 100.0, 0.5);
  EXPECT_NEAR(geo->longitude, -79.8, 1e-9);
}

TEST_F(SiteSunTest, AWallShadesTheGroundNorthOfItInWinterNotInSummer) {
  // The site: flat ground 0 m over 10 x 10 m in 0.1524 m cells, and a wall
  // 2.5 m tall running east-west across it. The site's x points south
  // (above), so the wall is the line x = 5 and north of it is x < 5.
  const double cell = 0.1524;
  const int n = 66;
  auto ground = flat(n, cell, 0.0, {0.0, 0.0});
  auto surface = ground;
  for (int y = 0; y < n; ++y) {
    for (int x = 0; x < n; ++x) {
      const double px = (x + 0.5) * cell;
      if (std::abs(px - 5.0) < 0.15) surface.heights[static_cast<std::size_t>(y * n + x)] = 2.5f;
    }
  }
  fs::create_directories(root_ / "layers" / "ground");
  fs::create_directories(root_ / "current");
  vg::save_height_map(ground, root_ / "layers" / "ground" / "ground.asc");
  vg::save_height_map(surface, root_ / "current" / "surface.asc");

  std::ostringstream log;
  const vg::SiteSun sun = vg::Site(root_).make_sun_layer(log);
  ASSERT_EQ(sun.months.size(), 12u);
  EXPECT_LT(sun.with_surface, sun.open);
  EXPECT_DOUBLE_EQ(sun.with_canopy, sun.with_structures);  // No canopy, no walls.
  // Just north of the wall (x = 4): in its shade all December day (the sun
  // at most 26 degrees up, in the south); in June (73 degrees at noon) in
  // sun most of the day, more than just south of it (x = 6), which loses
  // the early and late sun, rising and setting in the north, to the wall.
  const int north = static_cast<int>(4.0 / cell);
  const int south = static_cast<int>(6.0 / cell);
  const int row = n / 2;
  const auto at = [&](const vg::HeightMap& m, int x) {
    return m.heights[static_cast<std::size_t>(row * n + x)];
  };
  EXPECT_LT(at(sun.months[11], north), at(sun.months[11], south) - 3.0f);
  EXPECT_LT(at(sun.months[11], north), 1.0f);
  EXPECT_GT(at(sun.months[5], north), at(sun.months[5], south));
  EXPECT_GT(at(sun.months[5], south), at(sun.months[11], south));  // June's days are longer.
  for (const char* f : {"hours_01.asc", "hours_12.asc", "hours_year.asc", "sky_view.asc",
                        "layer.json"}) {
    EXPECT_TRUE(fs::is_regular_file(root_ / "layers" / "sun" / f)) << f;
  }
  EXPECT_NE(log.str().find("sun: "), std::string::npos);
}

TEST_F(SiteSunTest, SunChecksSayWhichOccludersAgreeWithWhatTheUserSaw) {
  // The wall scene: flat ground, a 2.5 m wall along x = 5 (north of it is
  // x < 5: the site's x points south).
  const double cell = 0.1524;
  const int n = 66;
  auto ground = flat(n, cell, 0.0, {0.0, 0.0});
  auto surface = ground;
  for (int y = 0; y < n; ++y) {
    for (int x = 0; x < n; ++x) {
      if (std::abs((x + 0.5) * cell - 5.0) < 0.15) {
        surface.heights[static_cast<std::size_t>(y * n + x)] = 2.5f;
      }
    }
  }
  fs::create_directories(root_ / "layers" / "ground");
  fs::create_directories(root_ / "layers" / "sun");
  fs::create_directories(root_ / "current");
  vg::save_height_map(ground, root_ / "layers" / "ground" / "ground.asc");
  vg::save_height_map(surface, root_ / "current" / "surface.asc");
  // The phone's AR session, placed in the site where its world is the site's.
  vg::Site(root_).place_tracking_frame("run-1", vg::MapTransform{});
  // December 15 2026 at local noon (17:00 UTC): 1 m north of the wall, 1 m
  // up, the user saw shade; 1 m south of it, sun. And one in a session the
  // site doesn't know.
  const double noon = 1797354000.0;  // 2026-12-15T17:00:00Z
  std::ofstream(root_ / "layers" / "sun" / "checks.csv")
      << "time_utc_s,tracking_frame,x,y,z,observed,note\n"
      << std::fixed << noon << ",run-1,4,5,1,shade,by the wall, north\n"
      << noon << ",run-1,6,5,1,sun,\n"
      << noon << ",other,6,5,1,sun,\n";
  std::ostringstream log;
  const vg::SunCheck check = vg::Site(root_).check_sun(log);
  EXPECT_EQ(check.checks, 3u);
  EXPECT_EQ(check.placed, 2u);
  EXPECT_EQ(check.agree[0], 1u);  // Open sky: sun everywhere, wrong north of the wall.
  EXPECT_EQ(check.agree[1], 2u);  // With the surface (the wall): both right.
  EXPECT_EQ(check.agree[3], 2u);
  std::ifstream result(root_ / "layers" / "sun" / "checks_result.csv");
  std::string header, first;
  std::getline(result, header);
  std::getline(result, first);
  EXPECT_NE(first.find("shade,"), std::string::npos) << first;
  EXPECT_NE(first.find("by the wall, north"), std::string::npos) << first;
}

TEST_F(SiteSunTest, TheSkylinePastWhatsMappedShadesTheLowSun) {
  // Open flat ground: nothing mapped stands on it.
  const double cell = 0.1524;
  const int n = 66;
  const auto ground = flat(n, cell, 0.0, {0.0, 0.0});
  fs::create_directories(root_ / "layers" / "ground");
  fs::create_directories(root_ / "current");
  vg::save_height_map(ground, root_ / "layers" / "ground" / "ground.asc");
  vg::save_height_map(ground, root_ / "current" / "surface.asc");
  const vg::SiteSun without = vg::Site(root_).make_sun_layer(log_);
  EXPECT_FALSE(without.skyline);
  EXPECT_DOUBLE_EQ(without.with_skyline, without.with_canopy);

  // The walk's skyline edges: from three spots on the ground, a far horizon
  // 20 degrees up all round. Written in the walk's frame: the site is it
  // turned 90 degrees and shifted (100, 0).
  const Eigen::Matrix3d site_from_walk =
      Eigen::AngleAxisd(3.14159265358979323846 / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d shift(100, 0, 0);
  std::vector<vg::SkylineRay> rays;
  for (const Eigen::Vector3d spot : {Eigen::Vector3d(3, 3, 1.5), Eigen::Vector3d(7, 3, 1.5),
                                     Eigen::Vector3d(5, 7, 1.5)}) {
    for (int a = 0; a < 360; ++a) {
      for (const double off : {0.2, 0.5, 0.8}) {
        const double az = (a + off) * 3.14159265358979323846 / 180.0;
        const double e = 20.0 * 3.14159265358979323846 / 180.0;
        vg::SkylineRay r;
        r.origin = site_from_walk.transpose() * (spot - shift);
        r.direction = site_from_walk.transpose() *
                      Eigen::Vector3d(std::cos(e) * std::cos(az), std::cos(e) * std::sin(az),
                                      std::sin(e));
        rays.push_back(r);
      }
    }
  }
  vg::save_skyline_rays(rays, root_ / "walks" / "w" / "skyline.csv");
  const vg::SiteSkyline sky = vg::Site(root_).make_skyline_layer(log_);
  EXPECT_EQ(sky.visits_with_rays, 1u);
  EXPECT_EQ(sky.unmapped, rays.size());  // Nothing mapped explains them.
  EXPECT_EQ(sky.skyline.known(), 72u);
  for (const auto& s : sky.skyline.segments) {
    EXPECT_EQ(s.source, vg::SkylineSegment::Source::Far);
  }
  EXPECT_TRUE(fs::is_regular_file(root_ / "layers" / "skyline" / "skyline.csv"));
  EXPECT_TRUE(fs::is_regular_file(root_ / "layers" / "skyline" / "layer.json"));

  // The sun layer now shades the low sun: most of all in December, whose
  // noon sun is 26 degrees up.
  const vg::SiteSun with = vg::Site(root_).make_sun_layer(log_);
  EXPECT_TRUE(with.skyline);
  EXPECT_LT(with.with_skyline, 0.8 * with.with_canopy);
  ASSERT_EQ(with.month_with_skyline.size(), 12u);
  const double june = with.month_with_skyline[5] / with.month_without_skyline[5];
  const double december = with.month_with_skyline[11] / with.month_without_skyline[11];
  EXPECT_LT(december, june);
  EXPECT_LT(december, 0.7);
}

}  // namespace
