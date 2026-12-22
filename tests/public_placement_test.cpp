#include "vg_core/public_placement.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <sstream>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

double ground_z(double x, double y) { return 0.04 * x - 0.03 * y + 0.002 * x * y; }

// A 12 x 8 m house on sloping ground, 40 m square.
vg::PublicLayers layers() {
  vg::PublicLayers l;
  l.ground.origin = Eigen::Vector2d(-20.0, -20.0);
  l.ground.cell_size = 1.0;
  l.ground.width = l.ground.height = 40;
  for (int r = 0; r < 40; ++r) {
    for (int c = 0; c < 40; ++c) {
      l.ground.heights.push_back(static_cast<float>(ground_z(-19.5 + c, -19.5 + r)));
    }
  }
  vg::PublicBuilding house;
  house.house = true;
  house.outline = {{-5.0, -4.0}, {7.0, -4.0}, {7.0, 4.0}, {-5.0, 4.0}};
  l.buildings.push_back(house);
  return l;
}

// The walls a walk saw (faces: 0 south, 1 east, 2 north, 3 west), standing
// `eave` inside the footprint, and the yard's ground, in a world placed in the
// site by `truth`.
vg::PlacementEvidence walk(const vg::MapTransform& truth, std::initializer_list<int> faces,
                           double eave) {
  const vg::MapTransform world_from_site = truth.inverse();
  vg::PlacementEvidence e;
  const double x0 = -5.0 + eave, x1 = 7.0 - eave, y0 = -4.0 + eave, y1 = 4.0 - eave;
  for (const int f : faces) {
    for (double s = 0.0; s <= 1.0; s += 0.02) {
      for (double h = 0.4; h < 2.8; h += 0.6) {
        Eigen::Vector2d p;
        if (f == 0) p = {x0 + s * (x1 - x0), y0};
        if (f == 1) p = {x1, y0 + s * (y1 - y0)};
        if (f == 2) p = {x0 + s * (x1 - x0), y1};
        if (f == 3) p = {x0, y0 + s * (y1 - y0)};
        e.walls.push_back(world_from_site.apply({p.x(), p.y(), ground_z(p.x(), p.y()) + h}));
      }
    }
  }
  for (double x = -15.0; x <= 15.0; x += 0.8) {
    for (double y = -15.0; y <= 15.0; y += 0.8) {
      if (x > -5.5 && x < 7.5 && y > -4.5 && y < 4.5) continue;
      e.ground.push_back(world_from_site.apply({x, y, ground_z(x, y)}));
    }
  }
  e.has_gps = true;
  e.heading_sigma = 4.0 * kDeg;
  // GPS: 5 degrees and 2.5 m off.
  e.start.yaw = truth.yaw + 5.0 * kDeg;
  e.start.translation = truth.translation + Eigen::Vector3d(2.0, -1.5, 0.0);
  e.start.translation.z() = 0.0;
  return e;
}

vg::MapTransform truth() {
  vg::MapTransform t;
  t.yaw = 30.0 * kDeg;
  t.translation = Eigen::Vector3d(1.5, -2.0, 0.7);
  return t;
}

vg::PublicPlacementConfig fast() {
  vg::PublicPlacementConfig c;
  c.step_deg = 2.0;  // A coarser search: a debug build is slow.
  c.step_m = 1.0;
  c.max_points = 800;
  return c;
}

TEST(PublicPlacementTest, ThreeFacesPlaceTheWalkAndMeasureTheEave) {
  std::ostringstream log;
  const vg::PublicPlacement p =
      vg::place_on_public_layers(layers(), walk(truth(), {0, 3, 2}, 0.8), fast(), log);
  ASSERT_TRUE(p.placed) << p.problem << "\n" << log.str();
  EXPECT_NEAR(p.site_from_world.yaw, truth().yaw, 0.3 * kDeg);
  EXPECT_LT((p.site_from_world.translation.head<2>() - truth().translation.head<2>()).norm(), 0.1)
      << log.str();
  EXPECT_NEAR(p.site_from_world.translation.z(), truth().translation.z(), 0.05);
  EXPECT_NEAR(p.eave, 0.8, 0.1);
  EXPECT_TRUE(p.corner);
  EXPECT_TRUE(p.opposite_faces);
  EXPECT_NEAR(p.moved_deg, -5.0, 0.3);
}

TEST(PublicPlacementTest, OneFaceIsNoCorner) {
  std::ostringstream log;
  const vg::PublicPlacement p =
      vg::place_on_public_layers(layers(), walk(truth(), {0}, 0.5), fast(), log);
  EXPECT_FALSE(p.placed);
  EXPECT_NE(p.problem.find("corner"), std::string::npos) << p.problem;
}

TEST(PublicPlacementTest, NeedsGpsAndAHouse) {
  std::ostringstream log;
  vg::PlacementEvidence e = walk(truth(), {0, 3}, 0.5);
  e.has_gps = false;
  EXPECT_FALSE(vg::place_on_public_layers(layers(), e, fast(), log).placed);
  vg::PublicLayers no_house = layers();
  no_house.buildings.front().house = false;
  const vg::PublicPlacement p =
      vg::place_on_public_layers(no_house, walk(truth(), {0, 3}, 0.5), fast(), log);
  EXPECT_FALSE(p.placed);
  EXPECT_NE(p.problem.find("house"), std::string::npos);
}

}  // namespace
