#include "vg_core/canopy_station.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>

#include "vg_core/semantics.hpp"
#include "vg_core/sky.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

// A tree's canopy: a slab 6-8 m up over [-3, 3] x [-3, 3] (as sky_test's).
bool in_canopy(const Eigen::Vector3d& p) {
  return std::abs(p.x()) <= 3.0 && std::abs(p.y()) <= 3.0 && p.z() >= 6.0 && p.z() <= 8.0;
}

// What a camera at eye, facing yaw and tilted up by pitch, sees: sky where
// its rays miss the canopy, tree (no depth reading: too far) where they hit.
std::pair<vg::DepthFrame, Eigen::Isometry3d> look(const Eigen::Vector3d& eye, double yaw,
                                                  double pitch) {
  vg::DepthFrame frame;
  frame.intrinsics = {32, 24, 20.0, 20.0, 16.0, 12.0};
  frame.depth.assign(32 * 24, 0.0f);
  frame.labels.assign(32 * 24, 0);
  const Eigen::Vector3d forward(std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw),
                                std::sin(pitch));
  const Eigen::Vector3d right = forward.cross(Eigen::Vector3d::UnitZ()).normalized();
  const Eigen::Vector3d down = forward.cross(right);
  Eigen::Isometry3d world_from_camera = Eigen::Isometry3d::Identity();
  world_from_camera.linear() << right, down, forward;
  world_from_camera.translation() = eye;
  for (int v = 0; v < 24; ++v) {
    for (int u = 0; u < 32; ++u) {
      const Eigen::Vector3d d =
          world_from_camera.linear() *
          Eigen::Vector3d((u + 0.5 - 16.0) / 20.0, (v + 0.5 - 12.0) / 20.0, 1.0).normalized();
      bool hit = false;
      for (double s = 0.1; s < 40.0 && !hit; s += 0.1) {
        hit = in_canopy(eye + d * s);
      }
      frame.labels[static_cast<std::size_t>(v * 32 + u)] = static_cast<std::uint8_t>(
          hit ? vg::SemanticClass::Tree : vg::SemanticClass::Sky);
    }
  }
  return {frame, world_from_camera};
}

// Standing at (x, y), looking up and turning a full circle, twice: once
// about 45 degrees up, once nearly straight up.
template <typename Add>
void sweep(double x, double y, Add add) {
  for (const double pitch : {45.0, 75.0}) {
    for (int k = 0; k < 8; ++k) {
      const auto [frame, pose] = look({x, y, 1.5}, k * kPi / 4.0, pitch * kPi / 180.0);
      add(frame, pose);
    }
  }
}

TEST(CanopyStationTest, FollowsTheSpotsAndHowMuchOfTheSkyOverheadEachHasSeen) {
  vg::CanopyStation station;
  // Looking down sees nothing overhead; a frame without labels, nothing.
  auto [down, pose] = look({0.0, 0.0, 1.5}, 0.0, -60.0 * kPi / 180.0);
  station.add(down, pose);
  ASSERT_EQ(station.spots().size(), 1u);
  EXPECT_EQ(station.spots()[0].frames, 0u);
  down.labels.clear();
  station.add(down, pose);
  EXPECT_EQ(station.spots()[0].frames, 0u);

  // Under the middle of the tree: most of the dome seen, much of it canopy.
  sweep(0.0, 0.0, [&](const auto& f, const auto& p) { station.add(f, p); });
  ASSERT_EQ(station.spots().size(), 1u);
  const vg::CanopySpot middle = station.spots()[0];
  EXPECT_EQ(middle.frames, 16u);
  EXPECT_GE(middle.seen, 0.9);
  EXPECT_GT(middle.cover, 0.4);
  EXPECT_FALSE(station.done());
  EXPECT_EQ(station.spots_done(), 1);

  // A step aside is the same spot; two metres on, a new one.
  sweep(0.8, 0.0, [&](const auto& f, const auto& p) { station.add(f, p); });
  EXPECT_EQ(station.spots().size(), 1u);
  sweep(2.5, 0.0, [&](const auto& f, const auto& p) { station.add(f, p); });
  ASSERT_EQ(station.spots().size(), 2u);
  EXPECT_EQ(station.current(), 1);
  // Out past the tree's edge: less of the dome is canopy.
  sweep(6.0, 0.0, [&](const auto& f, const auto& p) { station.add(f, p); });
  ASSERT_EQ(station.spots().size(), 3u);
  EXPECT_LT(station.spots()[2].cover, middle.cover);
  EXPECT_TRUE(station.done());
}

TEST(CanopyStationTest, ItsFramesFindTheCanopyThatWalksLookingDownMissed) {
  vg::HeightMap terrain;
  terrain.origin = {-20.0, -20.0};
  terrain.cell_size = 0.5;
  terrain.width = terrain.height = 80;
  terrain.heights.assign(80 * 80, 0.0f);
  vg::SkyConfig config;
  config.pixel_stride = 1;
  // A walk that looked down: no evidence overhead.
  vg::SkyEvidence walk(0.5);
  for (double x = -8.0; x <= 8.0; x += 2.0) {
    const auto [frame, pose] = look({x, 0.0, 1.5}, 0.0, -50.0 * kPi / 180.0);
    walk.add(frame, pose, config);
  }
  EXPECT_TRUE(vg::make_canopy(walk, terrain).cells.empty());

  // The station: three spots around the trunk, a sweep at each.
  vg::SkyEvidence station(0.5);
  for (const auto& [x, y] : {std::pair{-1.5, -1.0}, std::pair{1.5, -1.0}, std::pair{0.0, 1.5}}) {
    sweep(x, y, [&](const auto& f, const auto& p) { station.add(f, p, config); });
  }
  const vg::Canopy canopy = vg::make_canopy(station, terrain);
  ASSERT_FALSE(canopy.cells.empty());
  // Over the middle of the tree, canopy; and most of what's found is over
  // the tree (with three spots the hull is loose: more spots carve it).
  std::size_t over = 0;
  bool middle = false;
  for (const Eigen::Vector3i& c : canopy.cells) {
    const Eigen::Vector3d p = (c.cast<double>().array() + 0.5) * canopy.cell_size;
    over += std::abs(p.x()) <= 3.5 && std::abs(p.y()) <= 3.5 ? 1 : 0;
    middle = middle || (std::abs(p.x()) < 1.0 && std::abs(p.y()) < 1.0);
  }
  std::printf("canopy: %zu cells, %zu over the tree\n", canopy.cells.size(), over);
  EXPECT_TRUE(middle);
  EXPECT_GT(static_cast<double>(over), 0.5 * static_cast<double>(canopy.cells.size()));
}

}  // namespace
