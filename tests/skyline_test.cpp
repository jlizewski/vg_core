#include "vg_core/skyline.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>

#include "vg_core/semantics.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

// The scene: a far horizon 5 degrees up all round (far: the same from
// everywhere), and a house, a box over x 8-12, y -3-3, 6 m tall.
bool in_house(const Eigen::Vector3d& p) {
  return p.x() >= 8.0 && p.x() <= 12.0 && std::abs(p.y()) <= 3.0 && p.z() >= 0.0 && p.z() <= 6.0;
}

vg::SemanticClass what(const Eigen::Vector3d& eye, const Eigen::Vector3d& d) {
  for (double s = 0.1; s < 40.0; s += 0.1) {
    if (in_house(eye + d * s)) return vg::SemanticClass::Structure;
  }
  return d.z() > std::sin(5.0 * kDeg) ? vg::SemanticClass::Sky : vg::SemanticClass::Tree;
}

// A camera at eye facing yaw, tilted up by pitch and rolled by roll (a
// phone held sideways), seeing the scene.
std::pair<vg::DepthFrame, Eigen::Isometry3d> look(const Eigen::Vector3d& eye, double yaw,
                                                  double pitch, double roll = 0.0) {
  vg::DepthFrame frame;
  const int w = 48, h = 36;
  frame.intrinsics = {w, h, 30.0, 30.0, w / 2.0, h / 2.0};
  frame.depth.assign(static_cast<std::size_t>(w * h), 0.0f);
  frame.labels.assign(static_cast<std::size_t>(w * h), 0);
  const Eigen::Vector3d forward(std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw),
                                std::sin(pitch));
  const Eigen::Vector3d right0 = forward.cross(Eigen::Vector3d::UnitZ()).normalized();
  const Eigen::Vector3d down0 = forward.cross(right0);
  const Eigen::Vector3d right = std::cos(roll) * right0 + std::sin(roll) * down0;
  const Eigen::Vector3d down = forward.cross(right);
  Eigen::Isometry3d world_from_camera = Eigen::Isometry3d::Identity();
  world_from_camera.linear() << right, down, forward;
  world_from_camera.translation() = eye;
  for (int v = 0; v < h; ++v) {
    for (int u = 0; u < w; ++u) {
      const Eigen::Vector3d d = world_from_camera.linear() *
                                Eigen::Vector3d((u + 0.5 - w / 2.0) / 30.0,
                                                (v + 0.5 - h / 2.0) / 30.0, 1.0)
                                    .normalized();
      frame.labels[static_cast<std::size_t>(v * w + u)] = static_cast<std::uint8_t>(what(eye, d));
    }
  }
  return {frame, world_from_camera};
}

TEST(SkylineTest, TheSkysLowestEdgeAlongEachLineUpTheWorld) {
  vg::SkylineConfig config;
  config.stride = 1;
  // Facing away from the house: the far horizon, 5 degrees up.
  const auto [frame, pose] = look({0, 0, 1.5}, kPi, 10.0 * kDeg);
  const auto rays = vg::skyline_rays(frame, pose, config);
  ASSERT_EQ(rays.size(), 48u);
  for (const auto& r : rays) {
    EXPECT_NEAR(r.elevation_deg(), 5.0, 1.5);
    EXPECT_EQ(r.under, static_cast<int>(vg::SemanticClass::Tree));
    EXPECT_FALSE(r.near);
  }
  // The phone held sideways: the image's rows run up the world; the same.
  const auto [side, side_pose] = look({0, 0, 1.5}, kPi, 10.0 * kDeg, kPi / 2.0);
  const auto sideways = vg::skyline_rays(side, side_pose, config);
  ASSERT_EQ(sideways.size(), 36u);
  for (const auto& r : sideways) EXPECT_NEAR(r.elevation_deg(), 5.0, 1.5);
  // Facing the house: its roofline, atan(4.5 / 8) up at its middle.
  const auto [house, house_pose] = look({0, 0, 1.5}, 0.0, 10.0 * kDeg);
  const auto at_house = vg::skyline_rays(house, house_pose, config);
  ASSERT_FALSE(at_house.empty());
  const auto& middle = at_house[at_house.size() / 2];
  EXPECT_EQ(middle.under, static_cast<int>(vg::SemanticClass::Structure));
  EXPECT_NEAR(middle.elevation_deg(), std::atan(4.5 / 8.0) / kDeg, 2.0);
  // Looking up: sky to the frame's lower edge, so no ray; nor without labels.
  const auto [up, up_pose] = look({0, 0, 1.5}, kPi, 60.0 * kDeg);
  EXPECT_TRUE(vg::skyline_rays(up, up_pose, config).empty());
  auto unlabeled = frame;
  unlabeled.labels.clear();
  EXPECT_TRUE(vg::skyline_rays(unlabeled, pose, config).empty());
}

TEST(SkylineTest, RoundTripsThroughItsFile) {
  vg::SkylineRay r;
  r.t = 1.5;
  r.origin = {1, 2, 3};
  r.direction = Eigen::Vector3d(1, 0, 0.1).normalized();
  r.under = 4;
  r.near = true;
  const auto path = std::filesystem::temp_directory_path() / "vg_skyline_test.csv";
  vg::save_skyline_rays({r, r}, path);
  const auto back = vg::load_skyline_rays(path);
  std::filesystem::remove(path);
  ASSERT_EQ(back.size(), 2u);
  EXPECT_DOUBLE_EQ(back[0].t, 1.5);
  EXPECT_NEAR(back[0].direction.z(), r.direction.z(), 1e-6);
  EXPECT_EQ(back[1].under, 4);
  EXPECT_TRUE(back[1].near);
}

TEST(SkylineTest, AStationFollowsTheSpotsTheCircleSeenAndWhatsFar) {
  vg::SkylineStationConfig config;
  config.rays.stride = 1;
  vg::SkylineStation station(config);
  const auto sweep = [&](double x, double y) {
    for (int k = 0; k < 16; ++k) {
      for (const double pitch : {8.0, 14.0}) {
        const auto [f, p] = look({x, y, 1.5}, k * kPi / 8.0, pitch * kDeg);
        station.add(f, p);
      }
    }
  };
  // Looking up at the sky alone starts no spot.
  const auto [up, up_pose] = look({0, 0, 1.5}, kPi, 60.0 * kDeg);
  station.add(up, up_pose);
  EXPECT_TRUE(station.spots().empty());
  EXPECT_EQ(station.current(), -1);

  sweep(0.0, 0.0);
  ASSERT_EQ(station.spots().size(), 1u);
  EXPECT_GE(station.spots()[0].seen, 0.9);
  EXPECT_NEAR(station.spots()[0].horizon_deg, 5.0, 1.5);  // The far horizon, mostly.
  EXPECT_EQ(station.spots_done(), 1);
  EXPECT_FALSE(station.done());
  EXPECT_DOUBLE_EQ(station.far_share(), 0.0);  // One spot: nothing to compare.
  // The house, from here: around 29 degrees up at its middle (direction 0).
  EXPECT_NEAR(station.lowest(0)[0], std::atan(4.5 / 8.0) / kDeg, 3.0);

  // Two metres on: the same spot. Six metres across: a new one.
  sweep(0.0, 2.0);
  EXPECT_EQ(station.spots().size(), 1u);
  sweep(0.0, -6.0);
  ASSERT_EQ(station.spots().size(), 2u);
  EXPECT_EQ(station.current(), 1);
  EXPECT_TRUE(station.done());
  // The far horizon agrees from both; the house, near, doesn't.
  const double far = station.far_share();
  EXPECT_GT(far, 0.7);
  EXPECT_LT(far, 1.0);
}

}  // namespace
