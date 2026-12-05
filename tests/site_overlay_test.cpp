#include "vg_core/site_overlay.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace vg {
namespace {

constexpr double kPi = 3.14159265358979323846;

// A 10 x 10 m ground of 1 m cells at height 0.5, outside beyond a ring of one
// cell, with a 2 x 2 hole (Unknown, no height) in the middle.
GroundLayer square_ground() {
  GroundLayer g;
  g.heights.origin = Eigen::Vector2d(0, 0);
  g.heights.cell_size = 1.0;
  g.heights.width = 10;
  g.heights.height = 10;
  g.heights.heights.assign(100, 0.5f);
  g.state.assign(100, GroundState::Measured);
  for (int y = 0; y < 10; ++y) {
    for (int x = 0; x < 10; ++x) {
      const std::size_t i = static_cast<std::size_t>(y * 10 + x);
      if (x == 0 || y == 0 || x == 9 || y == 9) {
        g.state[i] = GroundState::Outside;
        g.heights.heights[i] = std::numeric_limits<float>::quiet_NaN();
      } else if (x >= 4 && x <= 5 && y >= 4 && y <= 5) {
        g.state[i] = GroundState::Unknown;
        g.heights.heights[i] = std::numeric_limits<float>::quiet_NaN();
      }
    }
  }
  return g;
}

std::vector<BoundaryVertex> square_boundary() {
  std::vector<BoundaryVertex> b(4);
  b[0].position = {1, 1};
  b[1].position = {9, 1};
  b[2].position = {9, 9};
  b[3].position = {1, 9};
  b[2].edge = BoundaryEdge::Structure;
  return b;
}

TEST(SiteOverlay, PlacesTheBoundaryAndCellsOnTheGroundInTheWorld) {
  // The session's world turned a quarter turn and shifted from the site.
  MapTransform site_from_world;
  site_from_world.yaw = kPi / 2;
  site_from_world.translation = Eigen::Vector3d(1, 2, 0.3);
  const SiteOverlay overlay =
      make_site_overlay(square_ground(), square_boundary(), site_from_world);

  // Every cell but the outside ring: 64, the hole's 4 among them.
  ASSERT_EQ(overlay.cells.size(), 64u);
  int unknown = 0;
  for (const auto& c : overlay.cells) {
    // Back in the site: a cell center at the ground's height (holes too).
    const Eigen::Vector3d site = site_from_world.apply(c.center);
    EXPECT_NEAR(site.z(), 0.5, 1e-6);
    EXPECT_NEAR(std::fmod(site.x(), 1.0), 0.5, 1e-6);
    EXPECT_GT(site.x(), 1.0);
    EXPECT_LT(site.x(), 9.0);
    unknown += c.state == GroundState::Unknown ? 1 : 0;
    // Its corners: a cell's size apart, on the (flat) ground.
    for (std::size_t k = 0; k < 4; ++k) {
      EXPECT_NEAR((c.corners[k] - c.corners[(k + 1) % 4]).norm(), 1.0, 1e-6);
      EXPECT_NEAR(site_from_world.apply(c.corners[k]).z(), 0.5, 1e-6);
    }
    EXPECT_TRUE(((c.corners[0] + c.corners[2]) / 2).isApprox(c.center, 1e-9));
  }
  EXPECT_EQ(unknown, 4);
  EXPECT_DOUBLE_EQ(overlay.cell_size, 1.0);
  EXPECT_NEAR(overlay.yaw, -kPi / 2, 1e-12);

  // The boundary: closed, a point at least every 25 cm, on the ground, each
  // stretch with its vertex's edge.
  ASSERT_GE(overlay.boundary.size(), 4u * 32u + 1u);
  EXPECT_TRUE(overlay.boundary.front().position.isApprox(overlay.boundary.back().position));
  int structure = 0;
  for (std::size_t i = 0; i + 1 < overlay.boundary.size(); ++i) {
    const auto& p = overlay.boundary[i];
    EXPECT_LE((overlay.boundary[i + 1].position - p.position).norm(), 0.25 + 1e-9);
    EXPECT_NEAR(site_from_world.apply(p.position).z(), 0.5, 1e-6);
    structure += p.edge == BoundaryEdge::Structure ? 1 : 0;
  }
  // Around the third vertex: half of each stretch beside it.
  EXPECT_EQ(structure, 32);
  const Eigen::Vector3d first = site_from_world.apply(overlay.boundary.front().position);
  EXPECT_NEAR(first.x(), 1.0, 1e-9);
  EXPECT_NEAR(first.y(), 1.0, 1e-9);
}

TEST(SiteOverlay, NeighboringCellsShareTheirCorners) {
  // A step in the ground: the left half at 0, the right half at 1 m.
  GroundLayer g = square_ground();
  for (int y = 0; y < 10; ++y) {
    for (int x = 5; x < 10; ++x) {
      float& h = g.heights.heights[static_cast<std::size_t>(y * 10 + x)];
      h = std::isnan(h) ? h : 1.0f;
    }
    for (int x = 0; x < 5; ++x) {
      float& h = g.heights.heights[static_cast<std::size_t>(y * 10 + x)];
      h = std::isnan(h) ? h : 0.0f;
    }
  }
  const SiteOverlay overlay = make_site_overlay(g, {}, MapTransform{});
  // Cells (4, 2) and (5, 2) meet at x = 5, halfway up the step.
  const SiteOverlay::Cell* left = nullptr;
  const SiteOverlay::Cell* right = nullptr;
  for (const auto& c : overlay.cells) {
    if (std::abs(c.center.y() - 2.5) < 1e-9 && std::abs(c.center.x() - 4.5) < 1e-9) left = &c;
    if (std::abs(c.center.y() - 2.5) < 1e-9 && std::abs(c.center.x() - 5.5) < 1e-9) right = &c;
  }
  ASSERT_NE(left, nullptr);
  ASSERT_NE(right, nullptr);
  EXPECT_TRUE(left->corners[1].isApprox(right->corners[0]));
  EXPECT_TRUE(left->corners[2].isApprox(right->corners[3]));
  EXPECT_NEAR(left->corners[1].z(), 0.5, 1e-6);
}

TEST(SiteOverlay, NoBoundaryIsNoLine) {
  const SiteOverlay overlay = make_site_overlay(square_ground(), {}, MapTransform{});
  EXPECT_TRUE(overlay.boundary.empty());
  EXPECT_EQ(overlay.cells.size(), 64u);
}

}  // namespace
}  // namespace vg
