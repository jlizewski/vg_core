#include "vg_core/public_world.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>

#include "vg_core/geo_reference.hpp"
#include "vg_core/json.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

vg::HeightMap grid(float value) {
  vg::HeightMap m;
  m.origin = {-20.0, -20.0};
  m.cell_size = 1.0;
  m.width = 40;
  m.height = 40;
  m.heights.assign(1600, value);
  return m;
}

// A plane through center rising rise m a metre towards +y (or -y).
vg::RoofPlane plane(double center_y, double rise) {
  vg::RoofPlane p;
  p.center = {0.0, center_y, 5.0};
  p.normal = Eigen::Vector3d(0.0, -rise, 1.0).normalized();
  return p;
}

// A 10 x 8 m gable house (its ridge along x at y = 6, 5.5 m up, eaves 3.5 m),
// a flat shed, a pink tree and a green one with no base.
vg::PublicLayers yard() {
  vg::PublicLayers layers;
  layers.anchor.latitude = 40.5;
  layers.anchor.longitude = -79.8;
  layers.anchor.ground_height = 300.0;
  layers.ground = grid(0.0f);
  layers.canopy_top = grid(std::numeric_limits<float>::quiet_NaN());
  vg::PublicBuilding house;
  house.id = "h";
  house.house = true;
  // Extra points along the outline: simplified back to its corners.
  house.outline = {{-5, 2}, {-2.5, 2}, {0, 2.01}, {2.5, 2}, {5, 2}, {5, 10}, {0, 10}, {-5, 10}};
  // Rising 0.5 m a metre from each eave (y 2 and 10) to the ridge (y 6).
  vg::RoofPlane south = plane(4.0, 0.5), north = plane(8.0, -0.5);
  south.center.z() = 4.5;
  north.center.z() = 4.5;
  house.planes = {south, north};
  layers.buildings.push_back(house);
  vg::PublicBuilding shed;
  shed.id = "s";
  shed.outline = {{8, -8}, {12, -8}, {12, -4}, {8, -4}};
  shed.flat_height = 2.5;
  layers.buildings.push_back(shed);
  vg::PublicTree pink;
  pink.top = {-10, -10};
  pink.height = 6.0;
  pink.radius = 2.5;
  pink.base = 1.5;
  pink.has_colour = true;
  pink.distinct_colour = true;
  pink.colour = {0.75f, 0.6f, 0.62f};
  vg::PublicTree green = pink;
  green.top = {10, 10};
  green.base = std::numeric_limits<double>::quiet_NaN();
  green.distinct_colour = false;
  layers.trees = {pink, green};
  return layers;
}

// The latitude and longitude e m east and n m north of (lat0, lon0): enu_offset inverted.
std::pair<double, double> at_offset(double lat0, double lon0, double e, double n) {
  double lat = lat0 + n / 111132.0, lon = lon0 + e / (111320.0 * std::cos(lat0 * kPi / 180.0));
  for (int i = 0; i < 3; ++i) {
    const Eigen::Vector3d got = vg::enu_offset(lat, lon, 0.0, lat0, lon0, 0.0);
    lat += (n - got.y()) / 111132.0;
    lon += (e - got.x()) / (111320.0 * std::cos(lat0 * kPi / 180.0));
  }
  return {lat, lon};
}

}  // namespace

TEST(PublicWorld, BuildsCleanBuildingsAndTrees) {
  const auto world = vg::build_public_world(yard(), {{-15, -15}, {-15, 15}, {15, 15}, {15, -15}});
  ASSERT_EQ(world.buildings.size(), 2u);
  const auto& house = world.buildings[0];
  EXPECT_TRUE(house.house);
  EXPECT_DOUBLE_EQ(house.base, 0.0);
  // One roof face a plane; the walls' tops: 4 corners plus the ridge's two ends.
  ASSERT_EQ(house.roofs.size(), 2u);
  ASSERT_EQ(house.wall.size(), 6u);
  double top = 0.0;
  for (const auto& p : house.wall) top = std::max(top, p.z());
  EXPECT_NEAR(top, 5.5, 1e-6);
  for (const auto& roof : house.roofs) {
    ASSERT_GE(roof.size(), 4u);
    for (const auto& p : roof) EXPECT_LE(p.z(), 5.5 + 1e-6);
  }
  const auto& shed = world.buildings[1];
  ASSERT_EQ(shed.roofs.size(), 1u);
  EXPECT_NEAR(shed.roofs[0][0].z(), 2.5, 1e-9);
  ASSERT_EQ(world.trees.size(), 2u);
  ASSERT_TRUE(world.trees[0].colour.has_value());
  EXPECT_FLOAT_EQ(world.trees[0].colour->x(), 0.75f);
  EXPECT_DOUBLE_EQ(world.trees[0].base, 1.5);
  EXPECT_FALSE(world.trees[1].colour.has_value());  // Green: the view's own greens.
  EXPECT_DOUBLE_EQ(world.trees[1].base, 0.35 * 6.0);
  // The boundary comes out counter-clockwise.
  ASSERT_EQ(world.boundary.size(), 4u);
  EXPECT_EQ(world.boundary[0], Eigen::Vector2d(15, -15));
  EXPECT_EQ(world.boundary[1], Eigen::Vector2d(15, 15));
}

TEST(PublicWorld, AveragesTheGroundPastTheSiteAndFillsItsGaps) {
  vg::SiteAnchor anchor;
  anchor.latitude = 40.5;
  anchor.longitude = -79.8;
  anchor.ground_height = 300.0;
  vg::PublicWorldConfig config;
  config.far_half_size = 50.0;
  config.far_cell = 10.0;
  std::vector<vg::LidarPoint> lidar;
  // Ground rising 1 m every 10 m east, but nothing in the north-east quarter;
  // a roof return that must not count.
  for (double e = -45; e < 50; e += 3) {
    for (double n = -45; n < 50; n += 3) {
      if (e > 0 && n > 0) continue;
      const auto [lat, lon] = at_offset(anchor.latitude, anchor.longitude, e, n);
      lidar.push_back({lat, lon, static_cast<float>(300.0 + e / 10.0), 2, 1, 1});
    }
  }
  const auto [lat, lon] = at_offset(anchor.latitude, anchor.longitude, -45, -45);
  lidar.push_back({lat, lon, 400.0f, 6, 1, 1});
  const auto far = vg::far_ground(lidar, anchor, config);
  ASSERT_EQ(far.width, 10);
  EXPECT_DOUBLE_EQ(far.x0, -50.0);
  auto at = [&](int x, int y) { return far.heights[static_cast<std::size_t>(y * 10 + x)]; };
  EXPECT_NEAR(at(0, 0), -4.5, 0.2);  // Not the roof's 100 m.
  EXPECT_NEAR(at(9, 0), 4.5, 0.2);
  for (const float v : far.heights) EXPECT_FALSE(std::isnan(v));  // The quarter filled in.
  EXPECT_EQ(vg::far_ground({}, anchor, config).width, 0);
}

TEST(PublicWorld, SavesTheWorldAsJson) {
  auto world = vg::build_public_world(yard(), {});
  world.name = "yard \"10\"";
  world.tree_colours = "NAIP 2022-05-09";
  world.site.heights[0] = std::numeric_limits<float>::quiet_NaN();
  const auto dir = std::filesystem::temp_directory_path() / "vg_public_world_test";
  std::filesystem::remove_all(dir);
  vg::save_public_world(dir, world);
  std::stringstream text;
  {
    std::ifstream in(dir / vg::public_file::kWorld);
    text << in.rdbuf();
  }
  const auto json = vg::JsonValue::parse(text.str());
  EXPECT_EQ(json.string_or("name", ""), "yard \"10\"");
  EXPECT_EQ(json.find("world"), nullptr);  // No ground past the site.
  const auto& site = *json.find("site");
  EXPECT_EQ(site.number_or("width", 0), 40);
  EXPECT_TRUE(site.find("heights")->as_array()[0].is_null());
  EXPECT_EQ(json.find("buildings")->as_array().size(), 2u);
  const auto& trees = json.find("trees")->as_array();
  ASSERT_EQ(trees.size(), 2u);
  EXPECT_EQ(trees[0].find("colour")->as_array().size(), 3u);
  EXPECT_EQ(trees[1].find("colour"), nullptr);
  EXPECT_EQ(json.string_or("tree_colours", ""), "NAIP 2022-05-09");
  std::filesystem::remove_all(dir);
}
