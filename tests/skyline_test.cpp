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

// The skyline from a spot, in a direction (radians, counter-clockwise from
// x): a far horizon 5 degrees up, and a neighbour's house past the site, a
// box over x 20-24, y -3-3, 8 m tall, wherever it stands higher.
double skyline_from(const Eigen::Vector3d& spot, double azimuth) {
  double up = 5.0 * kDeg;
  const Eigen::Vector2d u(std::cos(azimuth), std::sin(azimuth));
  for (double d = 0.5; d < 100.0; d += 0.05) {
    const Eigen::Vector2d p = spot.head<2>() + d * u;
    if (p.x() >= 20.0 && p.x() <= 24.0 && std::abs(p.y()) <= 3.0) {
      up = std::max(up, std::atan2(8.0 - spot.z(), d));
    }
  }
  return up;
}

// Edges seen from spots, every degree around (three rays a degree).
std::vector<vg::SkylineRay> edges_from(const std::vector<Eigen::Vector3d>& spots) {
  std::vector<vg::SkylineRay> rays;
  for (const auto& s : spots) {
    for (int a = 0; a < 360; ++a) {
      for (const double off : {0.2, 0.5, 0.8}) {
        const double az = (a + off) * kDeg;
        const double e = skyline_from(s, az);
        vg::SkylineRay r;
        r.origin = s;
        r.direction = Eigen::Vector3d(std::cos(e) * std::cos(az), std::cos(e) * std::sin(az),
                                      std::sin(e));
        rays.push_back(r);
      }
    }
  }
  return rays;
}

TEST(SkylineLayerTest, FarWhereSpotsAgreePlacedWhereTheyDontUnknownWhereNoneSaw) {
  const std::vector<Eigen::Vector3d> spots = {{0, 0, 1.5}, {0, -6, 1.5}, {-4, 4, 1.5}};
  const vg::Skyline sky = vg::make_skyline(edges_from(spots), {0, 0}, 10.0);
  ASSERT_EQ(sky.segments.size(), 72u);
  EXPECT_EQ(sky.known(), 72u);
  // Toward the house (direction 0: 0-5 degrees): placed near, not far.
  const auto& house = sky.segments[0];
  EXPECT_EQ(house.source, vg::SkylineSegment::Source::Placed);
  EXPECT_GE(house.distance, 15.0);
  EXPECT_LE(house.distance, 30.0);
  // The far side (180 degrees): far, 5 degrees up from everywhere.
  const auto& back = sky.segments[36];
  EXPECT_EQ(back.source, vg::SkylineSegment::Source::Far);
  EXPECT_LT(back.misfit_deg, 1.0);

  // From somewhere none of the spots stood: the house shades low sun toward
  // it; the far horizon shades under 5 degrees, not over.
  const Eigen::Vector3d at(2, 1, 0.1);
  const auto toward = [](double az_deg, double el_deg) {
    const double a = az_deg * kDeg, e = el_deg * kDeg;
    return Eigen::Vector3d(std::cos(e) * std::cos(a), std::cos(e) * std::sin(a), std::sin(e));
  };
  EXPECT_TRUE(sky.blocked(at, toward(-2, 15)));   // Under the house's top (about 21 deg).
  EXPECT_FALSE(sky.blocked(at, toward(-2, 30)));
  EXPECT_TRUE(sky.blocked(at, toward(180, 3)));   // Under the far horizon.
  EXPECT_FALSE(sky.blocked(at, toward(180, 8)));
  EXPECT_FALSE(sky.blocked(at, Eigen::Vector3d::UnitZ()));

  // Spots that saw only half the circle: the rest is unknown, and open.
  std::vector<vg::SkylineRay> half;
  for (const auto& r : edges_from(spots)) {
    if (r.direction.y() >= 0.0) half.push_back(r);
  }
  const vg::Skyline part = vg::make_skyline(half, {0, 0}, 10.0);
  EXPECT_LT(part.known(), 40u);
  EXPECT_FALSE(part.blocked(at, toward(-90, 1)));
  // One spot alone: what it saw is taken as far.
  const vg::Skyline one = vg::make_skyline(edges_from({{0, 0, 1.5}}), {0, 0}, 10.0);
  EXPECT_EQ(one.segments[36].source, vg::SkylineSegment::Source::Single);

  // Its file.
  const auto path = std::filesystem::temp_directory_path() / "vg_skyline_layer_test.csv";
  vg::save_skyline(sky, path);
  const vg::Skyline back_in = vg::load_skyline(path);
  std::filesystem::remove(path);
  ASSERT_EQ(back_in.segments.size(), 72u);
  EXPECT_DOUBLE_EQ(back_in.bin_deg, 5.0);
  EXPECT_EQ(back_in.segments[0].source, vg::SkylineSegment::Source::Placed);
  EXPECT_NEAR(back_in.segments[0].height, house.height, 1e-6);
  EXPECT_TRUE(back_in.blocked(at, toward(-2, 15)));
}

}  // namespace
