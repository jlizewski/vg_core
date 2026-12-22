#include "vg_core/wall_path.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include "vg_core/semantics.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

// A house 10 x 8 m, 3 m tall, on flat ground at z = 0.
constexpr double kHouseX = 10.0;
constexpr double kHouseY = 8.0;
constexpr double kHouseZ = 3.0;

// The camera at (x, y, 1.4), level, looking toward yaw (radians, from +x).
Eigen::Isometry3d camera_at(double x, double y, double yaw) {
  const Eigen::Vector3d forward(std::cos(yaw), std::sin(yaw), 0.0);
  const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d right = forward.cross(up);
  Eigen::Matrix3d r;
  r.col(0) = right;
  r.col(1) = -up;
  r.col(2) = forward;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = r;
  pose.translation() = Eigen::Vector3d(x, y, 1.4);
  return pose;
}

// What the camera sees: depth along its z, labelled ground or structure (the
// house's lowest `footing` metres labelled ground, as the labeller does a
// concrete-block footing).
vg::DepthFrame render(const Eigen::Isometry3d& world_from_camera, double time, bool house = true,
                      double footing = 0.0) {
  vg::DepthFrame frame;
  frame.timestamp = static_cast<vg::Timestamp>(std::llround(time * 1e9));
  frame.intrinsics.width = 80;
  frame.intrinsics.height = 60;
  frame.intrinsics.fx = 60.0;
  frame.intrinsics.fy = 60.0;
  frame.intrinsics.cx = 40.0;
  frame.intrinsics.cy = 30.0;
  const auto& k = frame.intrinsics;
  frame.depth.assign(static_cast<std::size_t>(k.width * k.height), 0.0f);
  frame.labels.assign(frame.depth.size(), static_cast<std::uint8_t>(vg::SemanticClass::Unknown));
  const Eigen::Vector3d o = world_from_camera.translation();
  for (int v = 0; v < k.height; ++v) {
    for (int u = 0; u < k.width; ++u) {
      const Eigen::Vector3d ray_c((u - k.cx) / k.fx, (v - k.cy) / k.fy, 1.0);  // z = 1: t is depth.
      const Eigen::Vector3d d = world_from_camera.linear() * ray_c;
      double best = std::numeric_limits<double>::infinity();
      vg::SemanticClass label = vg::SemanticClass::Unknown;
      if (d.z() < -1e-9) {
        best = -o.z() / d.z();
        label = vg::SemanticClass::Ground;
      }
      if (house) {
        // Slabs: the box [0, X] x [0, Y] x [0, Z].
        double t0 = 0.0, t1 = std::numeric_limits<double>::infinity();
        const double lo[3] = {0.0, 0.0, 0.0}, hi[3] = {kHouseX, kHouseY, kHouseZ};
        bool hit = true;
        for (int a = 0; a < 3 && hit; ++a) {
          if (std::abs(d[a]) < 1e-12) {
            hit = o[a] >= lo[a] && o[a] <= hi[a];
            continue;
          }
          double ta = (lo[a] - o[a]) / d[a], tb = (hi[a] - o[a]) / d[a];
          if (ta > tb) std::swap(ta, tb);
          t0 = std::max(t0, ta);
          t1 = std::min(t1, tb);
          hit = t0 <= t1;
        }
        if (hit && t0 > 0.0 && t0 < best) {
          best = t0;
          label =
              (o + t0 * d).z() < footing ? vg::SemanticClass::Ground : vg::SemanticClass::Structure;
        }
      }
      if (best < 20.0) {
        frame.depth[frame.index(u, v)] = static_cast<float>(best);
        frame.labels[frame.index(u, v)] = static_cast<std::uint8_t>(label);
      }
    }
  }
  return frame;
}

// Walks from a to b at 1 m/s, 10 frames a second, the camera at yaw.
struct Walker {
  vg::WallPath path;
  double time = 0.0;
  double footing = 0.0;

  const vg::WallPathState& walk(Eigen::Vector2d a, const Eigen::Vector2d& b, double yaw) {
    const int steps = std::max(1, static_cast<int>(std::lround((b - a).norm() / 0.1)));
    for (int i = 1; i <= steps; ++i) {
      const Eigen::Vector2d p = a + (b - a) * (static_cast<double>(i) / steps);
      const auto pose = camera_at(p.x(), p.y(), yaw);
      path.add_frame(render(pose, time, true, footing), pose);
      time += 0.1;
    }
    return path.state();
  }
  const vg::WallPathState& stand(const Eigen::Vector2d& at, double yaw, double seconds) {
    for (int i = 0; i < static_cast<int>(std::lround(seconds / 0.1)); ++i) {
      const auto pose = camera_at(at.x(), at.y(), yaw);
      path.add_frame(render(pose, time, true, footing), pose);
      time += 0.1;
    }
    return path.state();
  }
};

TEST(AWallPath, FollowsAStraightWallAtTheStandoff) {
  Walker w;
  // South face (y = 0), 2 m out, walking east, facing the wall (north).
  const auto& s = w.walk({1.0, -2.0}, {6.0, -2.0}, kPi / 2);
  ASSERT_TRUE(s.wall);
  EXPECT_NEAR(s.wall_distance, 2.0, 0.25);
  EXPECT_EQ(s.side, 1);  // The house on the left of travel.
  EXPECT_EQ(s.cue, vg::WallCue::None) << vg::wall_cue_name(s.cue);
  ASSERT_GE(s.path.size(), 8u);
  for (const auto& p : s.path) EXPECT_NEAR(p.y(), -2.0, 0.3) << p.transpose();
  EXPECT_GT(s.path.back().x(), 8.0);
  // The camera's spot: on the wall, ahead of the walker.
  EXPECT_NEAR(s.target.y(), 0.0, 0.3);
  EXPECT_GT(s.target.x(), 6.3);         // 1.5 m ahead, less the smoothing's lag at 1 m/s.
  EXPECT_NEAR(s.target.z(), 1.0, 0.1);  // Above the ground under the walker.
  EXPECT_FALSE(s.loop_closed);
}

TEST(AWallPath, TheSpotGlidesRatherThanHops) {
  Walker w;
  w.walk({1.0, -2.0}, {2.0, -2.0}, kPi / 2);
  Eigen::Vector3d last = w.path.state().target;
  double largest = 0.0;
  for (int i = 1; i <= 40; ++i) {
    const auto& s = w.walk({2.0 + 0.1 * (i - 1), -2.0}, {2.0 + 0.1 * i, -2.0}, kPi / 2);
    largest = std::max(largest, (s.target - last).norm());
    last = s.target;
  }
  // Walking 0.1 m a frame: the spot moves about that, never a cell's hop more.
  EXPECT_LT(largest, 0.16);
}

TEST(AWallPath, CarriesOnAlongAnUnseenWallNotTowardIt) {
  Walker w;
  w.walk({1.0, -2.0}, {5.5, -2.0}, kPi / 2);
  // Then on past what the camera saw of the wall, drifting toward it, the
  // camera looking away along the walk (it sees no more of the wall).
  const auto& s = w.walk({5.5, -2.0}, {7.5, -1.2}, kPi);
  ASSERT_GE(s.path.size(), 8u);
  for (const auto& p : s.path) EXPECT_LT(p.y(), -0.8) << p.transpose();
  EXPECT_GT(s.path.back().x(), 9.5);
}

TEST(AWallPath, LeadsTheCameraOntoTheWallNotYetSeen) {
  Walker w;
  // Along the south face, the camera turned back a little: it has seen the
  // wall only up to about beside the walker.
  w.walk({1.0, -2.0}, {4.0, -2.0}, kPi / 2 + 0.6);
  const auto& s = w.stand({4.0, -2.0}, kPi / 2 + 0.6, 3.0);
  ASSERT_TRUE(s.wall);
  // The spot leads on along the wall, past the end of what's been seen,
  // rather than holding at that end.
  EXPECT_GT(s.target.x(), 5.2) << s.target.transpose();
  EXPECT_NEAR(s.target.y(), 0.0, 0.3);
}

TEST(AWallPath, KeepsTheWallWhenTheWalkerStepsBack) {
  Walker w;
  w.walk({1.0, -2.0}, {5.0, -2.0}, kPi / 2);
  // Back the other way, to look again, still facing the wall.
  const auto& s = w.walk({5.0, -2.0}, {3.5, -2.0}, kPi / 2);
  ASSERT_TRUE(s.wall);
  EXPECT_NE(s.cue, vg::WallCue::NoWall);
  EXPECT_EQ(s.side, 1);  // Still the loop's way round.
  EXPECT_NEAR(s.wall_distance, 2.0, 0.25);
}

TEST(AWallPath, TakesAFootingLabelledGroundForWall) {
  Walker w;
  w.footing = 0.8;  // Concrete blocks under the siding, labelled ground.
  const auto& s = w.walk({1.0, -2.0}, {6.0, -2.0}, kPi / 2);
  ASSERT_TRUE(s.wall);
  EXPECT_NEAR(s.wall_distance, 2.0, 0.25);
  // The ground stays at the ground, not lifted to the footing's top.
  EXPECT_NEAR(s.position.z(), 0.0, 0.1);
  EXPECT_NEAR(s.target.z(), 1.0, 0.1);
}

TEST(AWallPath, TakesAWallRunningOutOfViewForWallUpClose) {
  // From 1.2 m, a camera aimed low sees the wall only to about 1.6 m up, short
  // of min_top, but the wall runs on out of the top of the view.
  vg::WallPath path;
  for (int i = 0; i < 30; ++i) {
    Eigen::Isometry3d pose = camera_at(1.0 + 0.1 * i, -1.2, kPi / 2);
    pose.linear() =
        pose.linear() * Eigen::AngleAxisd(-0.35, Eigen::Vector3d::UnitX()).toRotationMatrix();
    path.add_frame(render(pose, 0.1 * i), pose);
  }
  EXPECT_GT(path.state().wall_cells, 5u);
  EXPECT_TRUE(path.state().wall);
}

TEST(AWallPath, RoundsAnOutsideCorner) {
  Walker w;
  // Along the south face up to just short of the south-east corner.
  const auto& s = w.walk({2.0, -2.0}, {9.5, -2.0}, kPi / 2);
  ASSERT_GE(s.path.size(), 8u);
  // The path ahead turns north round the corner, staying off the house.
  const Eigen::Vector3d end = s.path.back();
  EXPECT_GT(end.x(), kHouseX + 1.0);
  EXPECT_GT(end.y(), -2.0 + 0.3);
  for (const auto& p : s.path) {
    const double dx = std::max({0.0 - p.x(), p.x() - kHouseX, 0.0});
    const double dy = std::max({0.0 - p.y(), p.y() - kHouseY, 0.0});
    EXPECT_GT(std::hypot(dx, dy), 1.0) << p.transpose();
  }
}

TEST(AWallPath, SaysStepOutWhenTooCloseAndTurnBackWhenFacingAway) {
  Walker w;
  w.walk({1.0, -2.0}, {4.0, -2.0}, kPi / 2);
  EXPECT_EQ(w.walk({4.0, -2.0}, {5.0, -0.6}, kPi / 2).cue, vg::WallCue::TooClose);
  w.walk({5.0, -0.6}, {3.0, -2.0}, kPi / 2);
  w.walk({3.0, -2.0}, {3.5, -2.0}, kPi / 2);
  // Turn the camera slowly (20 degrees a second) to the walk's direction
  // (east), still walking.
  vg::WallPathState last;
  for (int i = 1; i <= 45; ++i) {
    last = w.walk({3.5 + 0.1 * (i - 1), -2.0}, {3.5 + 0.1 * i, -2.0}, kPi / 2 - kPi / 2 * i / 45.0);
  }
  EXPECT_LT(last.turn_rate_deg, 30.0);
  EXPECT_EQ(last.cue, vg::WallCue::FaceTheWall) << vg::wall_cue_name(last.cue);
}

TEST(AWallPath, SaysTurnSlowerOnAQuickTurn) {
  Walker w;
  w.walk({1.0, -2.0}, {4.0, -2.0}, kPi / 2);
  vg::WallPathState last;
  for (int i = 1; i <= 3; ++i) {  // 30 degrees in 0.3 s.
    last = w.walk({4.0 + 0.1 * (i - 1), -2.0}, {4.0 + 0.1 * i, -2.0}, kPi / 2 + kPi / 6 * i / 3.0);
  }
  EXPECT_GT(last.turn_rate_deg, 30.0);
  EXPECT_EQ(last.cue, vg::WallCue::TurnSlower) << vg::wall_cue_name(last.cue);
}

TEST(AWallPath, ClosesTheLoopRoundTheHouse) {
  Walker w;
  // Anticlockwise, 2 m out, facing the house.
  const vg::WallPathState* s = &w.walk({5.0, -2.0}, {kHouseX + 2.0, -2.0}, kPi / 2);
  EXPECT_FALSE(s->loop_closed);
  s = &w.walk({kHouseX + 2.0, -2.0}, {kHouseX + 2.0, kHouseY + 2.0}, kPi);
  s = &w.walk({kHouseX + 2.0, kHouseY + 2.0}, {-2.0, kHouseY + 2.0}, -kPi / 2);
  s = &w.walk({-2.0, kHouseY + 2.0}, {-2.0, -2.0}, 0.0);
  EXPECT_FALSE(s->loop_closed);
  s = &w.walk({-2.0, -2.0}, {4.5, -2.0}, kPi / 2);
  EXPECT_TRUE(s->loop_closed);
  EXPECT_LT(s->loop_gap, 1.5);
  EXPECT_EQ(s->side, 1);
  EXPECT_NEAR(s->walked, 52.0 - 0.5, 1.0);
  EXPECT_EQ(s->jumps, 0);
}

TEST(AWallPath, SaysNoWallInTheOpen) {
  vg::WallPath path;
  for (int i = 0; i < 20; ++i) {
    const auto pose = camera_at(0.1 * i, 0.0, 0.0);
    path.add_frame(render(pose, 0.1 * i, false), pose);
  }
  EXPECT_FALSE(path.state().wall);
  EXPECT_EQ(path.state().cue, vg::WallCue::NoWall);
  EXPECT_TRUE(path.state().path.empty());
  EXPECT_EQ(path.state().wall_cells, 0u);
}

TEST(AWallPath, StartsOverAfterATrackingJump) {
  Walker w;
  w.walk({1.0, -2.0}, {6.0, -2.0}, kPi / 2);
  ASSERT_GT(w.path.walls().size(), 10u);
  const std::size_t trail = w.path.trail().size();
  // Tracking puts the walker 4 m away from one frame to the next.
  const auto pose = camera_at(6.0, -6.0, kPi / 2);
  const auto& s = w.path.add_frame(render(pose, w.time), pose);
  EXPECT_TRUE(s.jumped);
  EXPECT_EQ(s.jumps, 1);
  EXPECT_EQ(s.side, 0);
  EXPECT_EQ(w.path.trail().size(), 1u);
  EXPECT_EQ(w.path.previous_trail().size(), trail);
  EXPECT_GT(w.path.previous_walls().size(), 10u);
  EXPECT_NEAR(s.walked, 5.0, 0.3);  // The jump isn't walked.
}

TEST(AWallPath, IgnoresLowStructure) {
  // A bed, a bin: structure under 1.9 m is not wall.
  vg::WallPathConfig config;
  vg::WallPath path(config);
  for (int i = 0; i < 20; ++i) {
    // Looking down at the house's foot from above its top: only its lower
    // metre is in view.
    Eigen::Isometry3d pose = camera_at(1.0 + 0.1 * i, -1.5, kPi / 2);
    pose.linear() =
        pose.linear() * Eigen::AngleAxisd(-0.9, Eigen::Vector3d::UnitX()).toRotationMatrix();
    pose.translation().z() = 1.0;
    path.add_frame(render(pose, 0.1 * i), pose);
  }
  EXPECT_EQ(path.state().wall_cells, 0u);
}

}  // namespace
