#include "vg_core/landmarks.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <limits>
#include <random>

#include "vg_core/semantics.hpp"

namespace vg {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr auto kStructure = static_cast<std::uint8_t>(SemanticClass::Structure);

// A wall of textured points, 4 m wide and 2.5 m tall, 3 m north of the
// origin (y = 3), each with its own descriptor.
struct Wall {
  std::vector<Eigen::Vector3d> points;
  std::vector<std::vector<float>> descriptors;

  explicit Wall(int n = 400, std::uint32_t seed = 7) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> x(-2.0, 2.0), z(0.2, 2.7);
    std::normal_distribution<float> d(0.0f, 1.0f);
    for (int i = 0; i < n; ++i) {
      points.emplace_back(x(rng), 3.0, z(rng));
      descriptors.push_back(random_descriptor(rng, d));
    }
  }

  static std::vector<float> random_descriptor(std::mt19937& rng, std::normal_distribution<float>& d) {
    std::vector<float> v(kDescriptorSize);
    float norm = 0;
    for (auto& e : v) {
      e = d(rng);
      norm += e * e;
    }
    for (auto& e : v) {
      e /= std::sqrt(norm);
    }
    return v;
  }
};

CameraIntrinsics intrinsics() {
  CameraIntrinsics k;
  k.width = 640;
  k.height = 480;
  k.fx = k.fy = 460;
  k.cx = 319.5;
  k.cy = 239.5;
  return k;
}

// A camera at (x, y, 1.5) looking north (+y), level: OpenCV axes (x right,
// y down, z forward) in a z-up world.
Eigen::Isometry3d camera_at(double x, double y, double turn = 0.0) {
  Eigen::Matrix3d r;
  r.col(0) = Eigen::Vector3d(1, 0, 0);   // right: east
  r.col(1) = Eigen::Vector3d(0, 0, -1);  // down
  r.col(2) = Eigen::Vector3d(0, 1, 0);   // forward: north
  Eigen::Isometry3d m = Eigen::Isometry3d::Identity();
  m.linear() = Eigen::AngleAxisd(turn, Eigen::Vector3d::UnitZ()).toRotationMatrix() * r;
  m.translation() = Eigen::Vector3d(x, y, 1.5);
  return m;
}

Eigen::Isometry3d iso(const MapTransform& t) {
  Eigen::Isometry3d m = Eigen::Isometry3d::Identity();
  m.linear() = Eigen::AngleAxisd(t.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  m.translation() = t.translation;
  return m;
}

// The wall seen from camera (in the wall's world), as a run whose world is
// world_from_wall: features at the projected points (descriptors with a
// little noise; outliers: that share replaced by random ones), points in the
// run's world.
LandmarkView view_of(const Wall& wall, const Eigen::Isometry3d& camera,
                     const MapTransform& world_from_wall = {}, double outliers = 0.0,
                     std::uint32_t seed = 3) {
  std::mt19937 rng(seed);
  std::normal_distribution<float> noise(0.0f, 0.02f), d(0.0f, 1.0f);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  const auto k = intrinsics();
  LandmarkView v;
  v.features.width = k.width;
  v.features.height = k.height;
  v.intrinsics = k;
  const Eigen::Isometry3d to_world = iso(world_from_wall);
  v.world_from_camera = to_world * camera;
  const Eigen::Isometry3d camera_from_wall = camera.inverse();
  for (std::size_t i = 0; i < wall.points.size(); ++i) {
    const Eigen::Vector3d p = camera_from_wall * wall.points[i];
    if (p.z() < 0.3) {
      continue;
    }
    const double px = k.fx * p.x() / p.z() + k.cx, py = k.fy * p.y() / p.z() + k.cy;
    if (px < 0 || py < 0 || px >= k.width || py >= k.height) {
      continue;
    }
    v.features.points.emplace_back(static_cast<float>(px), static_cast<float>(py));
    v.features.scores.push_back(1.0f);
    std::vector<float> desc = wall.descriptors[i];
    if (u(rng) < outliers) {
      desc = Wall::random_descriptor(rng, d);
    } else {
      float norm = 0;
      for (auto& e : desc) {
        e += noise(rng);
        norm += e * e;
      }
      for (auto& e : desc) {
        e /= std::sqrt(norm);
      }
    }
    v.features.descriptors.insert(v.features.descriptors.end(), desc.begin(), desc.end());
    v.world.push_back((to_world * wall.points[i]).cast<float>());
    v.labels.push_back(kStructure);
  }
  return v;
}

// A capture of the wall: a sideways sweep from x = -1 to 1, 2.5 m off it.
Landmark captured(const Wall& wall) {
  LandmarkCapture capture;
  for (int i = 0; i <= 10; ++i) {
    auto v = view_of(wall, camera_at(-1.0 + 0.2 * i, 0.5), {}, 0.0, static_cast<std::uint32_t>(i));
    v.time = static_cast<Timestamp>(i) * 1'000'000'000;
    capture.add(v);
  }
  Landmark l = capture.landmark();
  l.id = "lm-test";
  l.tracking_frame = "frame-a";
  return l;
}

TEST(Landmarks, CaptureKeepsKeyframesAndSaysWhenDone) {
  const Wall wall;
  LandmarkCapture capture;
  CaptureProgress p;
  for (int i = 0; i <= 10; ++i) {
    auto v = view_of(wall, camera_at(-1.0 + 0.2 * i, 0.5));
    v.time = static_cast<Timestamp>(i) * 1'000'000'000;
    p = capture.add(v);
  }
  EXPECT_TRUE(p.done);
  EXPECT_GE(p.keyframes, 4);
  EXPECT_GE(p.points, 800);
  EXPECT_GT(p.span_deg, 15.0);
  EXPECT_DOUBLE_EQ(p.progress, 1.0);

  // Standing still adds nothing; facing away (no points) says why.
  LandmarkCapture still;
  for (int i = 0; i < 5; ++i) {
    p = still.add(view_of(wall, camera_at(0.0, 0.5)));
  }
  EXPECT_EQ(p.keyframes, 1);
  EXPECT_FALSE(p.done);
  p = still.add(view_of(wall, camera_at(0.0, 0.5, kPi)));
  EXPECT_FALSE(p.hint.empty());
}

TEST(Landmarks, SelfCheckPlacesItsOwnKeyframes) {
  const Wall wall;
  const auto l = captured(wall);
  const auto check = check_landmark(l);
  EXPECT_TRUE(check.ok) << check.why;
  EXPECT_GT(check.placed, 0);
  EXPECT_LT(check.worst_m, 0.05);
  EXPECT_GT(landmark_quality(l, check), 0.8);
}

TEST(Landmarks, LocatesAViewOfAnotherRun) {
  const Wall wall;
  const auto l = captured(wall);
  // Another AR session: its world turned 35 degrees and shifted.
  MapTransform other;
  other.yaw = 35.0 * kPi / 180.0;
  other.translation = Eigen::Vector3d(2.0, -1.0, 0.1);
  const auto v = view_of(wall, camera_at(0.6, 0.8, 0.15), other, 0.3, 11);
  const auto fix = locate(l, v);
  ASSERT_TRUE(fix.ok) << fix.why;
  EXPECT_NEAR(fix.view_from_landmark.yaw, other.yaw, 1e-3);
  EXPECT_LT((fix.view_from_landmark.translation - other.translation).norm(), 0.01);
  EXPECT_GE(fix.inliers, 30);
  EXPECT_GE(fix.cells, 4);
  // The wall's fitting points spread over its height...
  EXPECT_GT(fix.height_spread, LocateOptions{}.min_height_spread);
  // ...matches spread less than asked are all on one flat surface: dropped.
  LocateOptions flat;
  flat.min_height_spread = fix.height_spread + 0.1;
  const auto dropped = locate(l, v, flat);
  EXPECT_FALSE(dropped.ok);
  EXPECT_NE(dropped.why.find("flat"), std::string::npos) << dropped.why;

  // A view of something else matches nothing.
  const Wall elsewhere(400, 99);
  EXPECT_FALSE(locate(l, view_of(elsewhere, camera_at(0.0, 0.5), other)).ok);
  // Nor does a view with no features.
  EXPECT_FALSE(locate(l, LandmarkView{}).ok);
}

TEST(Landmarks, PooledViewsPlaceWhatEachAloneCannot) {
  const Wall wall;
  const auto l = captured(wall);
  MapTransform other;
  other.yaw = -0.7;
  other.translation = Eigen::Vector3d(1.0, 3.0, -0.2);
  // Three views along the wall, each matching some of it.
  std::vector<LandmarkView> views;
  for (int i = 0; i < 3; ++i) {
    views.push_back(view_of(wall, camera_at(-0.6 + 0.6 * i, 0.7), other, 0.3,
                            static_cast<std::uint32_t>(60 + i)));
  }
  // One alone falls short of a bar set above what any one view fits...
  LocateOptions strict;
  int most = 0;
  for (const auto& v : views) {
    const auto single = locate(l, v);
    ASSERT_TRUE(single.ok) << single.why;
    most = std::max(most, single.inliers);
  }
  strict.min_inliers = most + 20;
  EXPECT_FALSE(locate(l, views.back(), strict).ok);
  // ...the three together clear it, at the right place.
  std::vector<LandmarkMatches> m;
  for (const auto& v : views) {
    m.push_back(match_landmark(l, v, strict));
  }
  const auto pooled = locate_pooled({&views[0], &views[1], &views[2]}, {&m[0], &m[1], &m[2]}, strict);
  ASSERT_TRUE(pooled.ok) << pooled.why;
  EXPECT_GT(pooled.inliers, most);
  EXPECT_NEAR(pooled.view_from_landmark.yaw, other.yaw, 1e-3);
  EXPECT_LT((pooled.view_from_landmark.translation - other.translation).norm(), 0.01);
  // One view pooled is locate().
  const auto one = locate_pooled({&views[2]}, {&m[2]});
  const auto direct = locate(l, views[2]);
  EXPECT_EQ(one.inliers, direct.inliers);
  EXPECT_DOUBLE_EQ(one.view_from_landmark.yaw, direct.view_from_landmark.yaw);
}

TEST(Landmarks, FinderIsClearOnceFixesAgree) {
  const Wall wall;
  auto l = captured(wall);
  MapTransform site_from_landmark;
  site_from_landmark.yaw = -0.4;
  site_from_landmark.translation = Eigen::Vector3d(5.0, 2.0, 0.0);
  MapTransform other;
  other.yaw = 1.2;
  other.translation = Eigen::Vector3d(-3.0, 4.0, 0.2);
  LandmarkFinder finder({{l, site_from_landmark}});
  // A view facing away first: no fix.
  EXPECT_FALSE(finder.add(view_of(wall, camera_at(0.0, 0.5, kPi), other)).has_fix);
  LandmarkFinder::State s;
  for (int i = 0; i < 3; ++i) {
    s = finder.add(view_of(wall, camera_at(-0.3 + 0.3 * i, 0.6), other, 0.2,
                           static_cast<std::uint32_t>(20 + i)));
  }
  ASSERT_TRUE(s.clear);
  EXPECT_EQ(s.landmark, "lm-test");
  // The run's world in the site: the landmark's placement after the run's
  // world to the landmark's.
  const MapTransform expected = site_from_landmark.after(other.inverse());
  EXPECT_LT(placement_distance(s.site_from_world, expected, Eigen::Vector3d(0, 0, 0)), 0.02);
  EXPECT_LT(placement_turn_deg(s.site_from_world, expected), 0.1);
  finder.reset();
  EXPECT_FALSE(finder.state().clear);
}

// The finder of FinderIsClearOnceFixesAgree's setup, and where it should
// place the run.
struct FinderSetup {
  Wall wall;
  Landmark landmark;
  MapTransform site_from_landmark, other;
  FinderSetup() : landmark(captured(wall)) {
    site_from_landmark.yaw = -0.4;
    site_from_landmark.translation = Eigen::Vector3d(5.0, 2.0, 0.0);
    other.yaw = 1.2;
    other.translation = Eigen::Vector3d(-3.0, 4.0, 0.2);
  }
  MapTransform expected(const MapTransform& world_from_wall) const {
    return site_from_landmark.after(world_from_wall.inverse());
  }
  LandmarkView view(int i, const MapTransform& world_from_wall, double seconds) const {
    auto v = view_of(wall, camera_at(-0.3 + 0.1 * (i % 7), 0.6), world_from_wall, 0.2,
                     static_cast<std::uint32_t>(40 + i));
    v.time = static_cast<Timestamp>(seconds * 1e9);
    return v;
  }
};

TEST(Landmarks, FinderVetoesFixesFarOffTheHeading) {
  const FinderSetup f;
  const double yaw = f.expected(f.other).yaw;
  LandmarkFinder finder({{f.landmark, f.site_from_landmark}});
  // A heading turned 180 degrees from the truth (as a look-alike would be):
  // every fix is dropped.
  finder.set_heading(HeadingPrior{yaw + kPi, 5.0 * kPi / 180.0});
  for (int i = 0; i < 4; ++i) {
    finder.add(f.view(i, f.other, i));
  }
  EXPECT_FALSE(finder.state().clear);
  EXPECT_EQ(finder.state().vetoed, 4);
  EXPECT_TRUE(finder.state().last_vetoed);
  EXPECT_NE(finder.state().last.why.find("vetoed"), std::string::npos);
  // A heading 20 degrees off, within the veto: placed.
  finder.reset();
  finder.set_heading(HeadingPrior{yaw + 20.0 * kPi / 180.0, 5.0 * kPi / 180.0});
  for (int i = 0; i < 3; ++i) {
    finder.add(f.view(i, f.other, i));
  }
  EXPECT_TRUE(finder.state().clear);
  // An unsure heading (60 degrees, 1-sigma) widens the veto to 180: nothing
  // is refused.
  finder.reset();
  finder.set_heading(HeadingPrior{yaw + kPi * 0.9, 60.0 * kPi / 180.0});
  for (int i = 0; i < 3; ++i) {
    finder.add(f.view(i, f.other, i));
  }
  EXPECT_TRUE(finder.state().clear);
  EXPECT_EQ(finder.state().vetoed, 0);
}

TEST(Landmarks, FinderAgreesOverTimeWithAWindowInSeconds) {
  const FinderSetup f;
  FinderOptions sparse;
  sparse.agree = 2;
  sparse.window_s = 60.0;
  sparse.pool_s = 0.0;  // Lawn views fix on nothing of their own.
  LandmarkFinder by_time({{f.landmark, f.site_from_landmark}}, sparse);
  FinderOptions by_tries_options = sparse;
  by_tries_options.window_s = 0.0;
  LandmarkFinder by_tries({{f.landmark, f.site_from_landmark}}, by_tries_options);
  // A fix, ten views of lawn (no fix) over 30 s, then another fix.
  const Wall lawn(400, 99);
  for (auto* finder : {&by_time, &by_tries}) {
    finder->add(f.view(0, f.other, 0.0));
    for (int i = 0; i < 10; ++i) {
      auto v = view_of(lawn, camera_at(0.0, 0.5), f.other);
      v.time = static_cast<Timestamp>((1.0 + 3.0 * i) * 1e9);
      finder->add(v);
    }
    finder->add(f.view(1, f.other, 32.0));
  }
  EXPECT_TRUE(by_time.state().clear);
  EXPECT_EQ(by_time.state().agreeing, 2);
  EXPECT_LT(placement_distance(by_time.state().site_from_world, f.expected(f.other), Eigen::Vector3d::Zero()), 0.05);
  // Counted in tries, the first fix fell out of the window.
  EXPECT_FALSE(by_tries.state().clear);
}

TEST(Landmarks, FinderReplacesAPlacementFixesKeepDisagreeingWith) {
  const FinderSetup f;
  FinderOptions options;
  options.window_s = 10.0;
  options.replace_after = 3;
  LandmarkFinder finder({{f.landmark, f.site_from_landmark}}, options);
  for (int i = 0; i < 3; ++i) {
    finder.add(f.view(i, f.other, i));
  }
  ASSERT_TRUE(finder.state().clear);
  // The run's world jumps (or the first placement was wrong): 2 m and 10
  // degrees. Two fixes there don't yet outvote the placement...
  MapTransform jumped = f.other;
  jumped.yaw += 10.0 * kPi / 180.0;
  jumped.translation += Eigen::Vector3d(2.0, 0.0, 0.0);
  for (int i = 0; i < 2; ++i) {
    finder.add(f.view(10 + i, jumped, 20.0 + i));
  }
  EXPECT_EQ(finder.state().replaced, 0);
  EXPECT_LT(placement_distance(finder.state().site_from_world, f.expected(f.other), Eigen::Vector3d::Zero()), 0.05);
  // ...a third does: it replaces the placement.
  finder.add(f.view(12, jumped, 22.0));
  EXPECT_EQ(finder.state().replaced, 1);
  EXPECT_TRUE(finder.state().moved);
  EXPECT_TRUE(finder.state().clear);
  EXPECT_LT(placement_distance(finder.state().site_from_world, f.expected(jumped), Eigen::Vector3d::Zero()), 0.05);
  // With replace_after 0, the default, it's kept.
  options.replace_after = FinderOptions{}.replace_after;
  ASSERT_EQ(options.replace_after, 0);
  LandmarkFinder keeps({{f.landmark, f.site_from_landmark}}, options);
  for (int i = 0; i < 3; ++i) {
    keeps.add(f.view(i, f.other, i));
  }
  for (int i = 0; i < 4; ++i) {
    keeps.add(f.view(10 + i, jumped, 20.0 + i));
  }
  EXPECT_EQ(keeps.state().replaced, 0);
}

TEST(Landmarks, FinderPoolsTheViewsOfTheLastSeconds) {
  const FinderSetup f;
  // A bar no single view clears.
  FinderOptions options;
  int most = 0;
  for (int i = 0; i < 6; ++i) {
    most = std::max(most, locate(f.landmark, f.view(i, f.other, i)).inliers);
  }
  options.locate.min_inliers = most + 20;
  FinderOptions alone = options;
  alone.pool_s = 0.0;
  // Views 1 s apart: pooled, they place the run, at the right place.
  LandmarkFinder pooled({{f.landmark, f.site_from_landmark}}, options);
  LandmarkFinder single({{f.landmark, f.site_from_landmark}}, alone);
  for (int i = 0; i < 6; ++i) {
    pooled.add(f.view(i, f.other, i));
    single.add(f.view(i, f.other, i));
  }
  ASSERT_TRUE(pooled.state().clear) << pooled.state().last.why;
  EXPECT_GT(pooled.state().pooled_views, 1);
  EXPECT_GT(pooled.state().last.inliers, most);
  EXPECT_LT(placement_distance(pooled.state().site_from_world, f.expected(f.other), Eigen::Vector3d::Zero()), 0.05);
  EXPECT_LT(placement_turn_deg(pooled.state().site_from_world, f.expected(f.other)), 0.2);
  EXPECT_FALSE(single.state().has_fix);
  EXPECT_EQ(single.state().pooled_views, 1);
  // Views further apart than pool_s are each alone.
  LandmarkFinder sparse({{f.landmark, f.site_from_landmark}}, options);
  for (int i = 0; i < 6; ++i) {
    sparse.add(f.view(i, f.other, 10.0 * i));
  }
  EXPECT_FALSE(sparse.state().has_fix);
  EXPECT_EQ(sparse.state().pooled_views, 1);
  // At most pool_views earlier views join.
  options.pool_views = 2;
  LandmarkFinder capped({{f.landmark, f.site_from_landmark}}, options);
  for (int i = 0; i < 6; ++i) {
    capped.add(f.view(i, f.other, 0.5 * i));
  }
  EXPECT_EQ(capped.state().pooled_views, 3);
  // A view of something else right after: pooled, it fixes on the views
  // before it; asked for its own fitting matches, it doesn't.
  const Wall lawn(400, 99);
  auto away = view_of(lawn, camera_at(0.0, 0.5), f.other);
  away.time = static_cast<Timestamp>(5.5e9);
  LandmarkFinder echo({{f.landmark, f.site_from_landmark}}, FinderOptions{});
  FinderOptions own_options;
  own_options.pool_own_inliers = 10;
  LandmarkFinder own({{f.landmark, f.site_from_landmark}}, own_options);
  for (auto* finder : {&echo, &own}) {
    for (int i = 0; i < 5; ++i) {
      finder->add(f.view(i, f.other, i));
    }
    finder->add(away);
  }
  EXPECT_TRUE(echo.state().last.ok);
  EXPECT_EQ(echo.state().last.last_view_inliers, 0);
  EXPECT_FALSE(own.state().last.ok);
  EXPECT_NE(own.state().last.why.find("own"), std::string::npos) << own.state().last.why;
  // reset() empties the pool.
  pooled.reset();
  pooled.add(f.view(0, f.other, 6.5));
  EXPECT_EQ(pooled.state().pooled_views, 1);
}

TEST(Landmarks, HeadingFromGpsIsTheRunsAgainstTheSites) {
  GeoReference run, site;
  run.heading = 0.5;
  run.heading_sigma = 0.03;
  site.heading = 0.2;
  site.heading_sigma = 0.04;
  const auto h = heading_from_gps(run, site);
  ASSERT_TRUE(h.has_value());
  EXPECT_NEAR(h->yaw, 0.3, 1e-12);
  EXPECT_NEAR(h->sigma, 0.05, 1e-12);
  // The run's heading not yet observed: no prior.
  run.heading_sigma = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(heading_from_gps(run, site).has_value());
}

TEST(Landmarks, AddingALookKeepsItInTheLandmarksWorld) {
  const Wall wall;
  auto l = captured(wall);
  const std::size_t before = l.keyframes.size();
  MapTransform other;
  other.yaw = 0.7;
  other.translation = Eigen::Vector3d(1.0, 1.0, 0.0);
  const auto v = view_of(wall, camera_at(0.2, 1.0), other, 0.0, 5);
  const auto fix = locate(l, v);
  ASSERT_TRUE(fix.ok) << fix.why;
  add_look(l, v, fix, "20261208-090000");
  ASSERT_EQ(l.keyframes.size(), before + 1);
  const auto& k = l.keyframes.back();
  EXPECT_EQ(k.visit, "20261208-090000");
  // Its points are back on the wall (y = 3 in the landmark's world).
  for (const auto& p : k.world) {
    EXPECT_NEAR(p.y(), 3.0, 0.02);
  }
  EXPECT_LT((k.world_from_camera.translation() - camera_at(0.2, 1.0).translation()).norm(), 0.02);

  // At most max_keyframes, the newest kept.
  for (int i = 0; i < 6; ++i) {
    add_look(l, v, fix, "20261208-090000", {}, static_cast<int>(before) + 2);
  }
  EXPECT_EQ(static_cast<int>(l.keyframes.size()), static_cast<int>(before) + 2);
}

TEST(Landmarks, SavesAndLoads) {
  const Wall wall;
  auto l = captured(wall);
  l.name = "House corner, by the door";
  l.kind = landmark_kind::kPrimary;
  l.created = "2026-12-07T12:00:00Z";
  l.quality = 0.9;
  l.keyframes[0].jpeg = {0xFF, 0xD8, 0xFF, 0xD9};
  const auto dir = std::filesystem::temp_directory_path() / "vg_landmarks_test";
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  save_landmark(dir, l);
  const auto loaded = load_landmarks(dir);
  ASSERT_EQ(loaded.size(), 1u);
  const auto& m = loaded[0];
  EXPECT_EQ(m.id, l.id);
  EXPECT_EQ(m.name, "House corner  by the door");  // Commas don't survive the CSV.
  EXPECT_EQ(m.tracking_frame, "frame-a");
  EXPECT_EQ(m.keyframes.size(), l.keyframes.size());
  EXPECT_EQ(m.points(), l.points());
  EXPECT_EQ(m.keyframes[0].jpeg.size(), 4u);
  EXPECT_LT((m.keyframes[1].world_from_camera.translation() -
             l.keyframes[1].world_from_camera.translation()).norm(), 1e-6);
  // Descriptors are kept to 8 bits: alike, not equal.
  float dot = 0;
  for (int d = 0; d < kDescriptorSize; ++d) {
    dot += m.keyframes[0].descriptor(0)[d] * l.keyframes[0].descriptor(0)[d];
  }
  EXPECT_GT(dot, 0.99f);
  // Still located as before.
  MapTransform other;
  other.yaw = 0.3;
  EXPECT_TRUE(locate(m, view_of(wall, camera_at(0.1, 0.7), other, 0.1, 4)).ok);
  // Saving again replaces it; removing takes it out.
  save_landmark(dir, m);
  EXPECT_EQ(load_landmarks(dir).size(), 1u);
  remove_landmark(dir, m.id);
  EXPECT_TRUE(load_landmarks(dir).empty());
  EXPECT_FALSE(std::filesystem::exists(dir / m.id));
  std::filesystem::remove_all(dir);
}

TEST(Landmarks, MakeViewLiftsFeaturesWithDepth) {
  // A wall 2 m in front: depth 2 everywhere but a step in one corner.
  DepthFrame depth;
  depth.intrinsics.width = 160;
  depth.intrinsics.height = 120;
  depth.intrinsics.fx = depth.intrinsics.fy = 115;
  depth.intrinsics.cx = 79.5;
  depth.intrinsics.cy = 59.5;
  depth.depth.assign(160 * 120, 2.0f);
  depth.labels.assign(160 * 120, kStructure);
  for (int v = 0; v < 30; ++v) {
    for (int u = 0; u < 30; ++u) {
      depth.depth[depth.index(u, v)] = 4.0f;
    }
  }
  ImageFeatures f;
  f.width = 640;
  f.height = 480;
  f.points = {{319.5f, 239.5f}, {100.0f, 300.0f}, {121.0f, 117.0f}};  // The last on the step's edge.
  f.scores.assign(3, 1.0f);
  f.descriptors.assign(3 * kDescriptorSize, 0.125f);
  const Eigen::Isometry3d camera = camera_at(1.0, 0.0);
  const auto v = make_view(f, intrinsics(), &depth, camera, 0);
  ASSERT_TRUE(v.has_point(0));
  EXPECT_LT((v.world[0].cast<double>() - Eigen::Vector3d(1.0, 2.0, 1.5)).norm(), 1e-3);
  ASSERT_TRUE(v.has_point(1));
  EXPECT_NEAR(v.world[1].y(), 2.0, 1e-3);
  EXPECT_EQ(v.labels[1], kStructure);
  EXPECT_FALSE(v.has_point(2));
  EXPECT_EQ(v.structure_points(), 2u);
}

TEST(Landmarks, MakeViewSkipsPointsOnFlatSurfaces) {
  // Paving 1.5 m below a camera looking straight down: a flat surface.
  DepthFrame depth;
  depth.intrinsics.width = 160;
  depth.intrinsics.height = 120;
  depth.intrinsics.fx = depth.intrinsics.fy = 115;
  depth.intrinsics.cx = 79.5;
  depth.intrinsics.cy = 59.5;
  depth.depth.assign(160 * 120, 1.5f);
  depth.labels.assign(160 * 120, kStructure);
  ImageFeatures f;
  f.width = 640;
  f.height = 480;
  f.points = {{319.5f, 239.5f}, {200.0f, 300.0f}};
  f.scores.assign(2, 1.0f);
  f.descriptors.assign(2 * kDescriptorSize, 0.125f);
  Eigen::Isometry3d down = Eigen::Isometry3d::Identity();
  down.linear().col(0) = Eigen::Vector3d(1, 0, 0);   // right: east
  down.linear().col(1) = Eigen::Vector3d(0, -1, 0);  // down the image: south
  down.linear().col(2) = Eigen::Vector3d(0, 0, -1);  // forward: down
  down.translation() = Eigen::Vector3d(0, 0, 1.5);
  LiftOptions skip;
  skip.max_surface_up = 0.8;
  const auto v = make_view(f, intrinsics(), &depth, down, 0, skip);
  EXPECT_FALSE(v.has_point(0));
  EXPECT_FALSE(v.has_point(1));
  // Kept by default.
  const auto kept = make_view(f, intrinsics(), &depth, down, 0);
  ASSERT_TRUE(kept.has_point(0));
  EXPECT_NEAR(kept.world[0].z(), 0.0, 1e-3);
  // A wall seen level (MakeViewLiftsFeaturesWithDepth) keeps its points.
}

// A stand-in for the XFeat model: one keypoint peak, in output cell (3, 1)
// at offset (row 2, column 5), descriptors all alike.
class OnePeak : public InferenceBackend {
 public:
  Tensor input() const override { return {64, 32, 3, true}; }
  Tensor output() const override { return {8, 4, 130, true}; }
  bool float_input() const override { return true; }
  std::string name() const override { return "one peak"; }
  void run(const void*, float* out) override {
    const int cells = 8 * 4;
    std::fill(out, out + 130 * cells, 0.0f);
    for (int c = 0; c < 64; ++c) {
      for (int i = 0; i < cells; ++i) {
        out[c * cells + i] = 0.125f;
      }
    }
    for (int i = 0; i < cells; ++i) {
      out[(64 + 64) * cells + i] = 1.0f;  // The dustbin.
      out[129 * cells + i] = 1.0f;        // Reliable everywhere.
    }
    const int cell = 3 * 4 + 1;
    out[(64 + 2 * 8 + 5) * cells + cell] = 0.9f;
    out[(64 + 64) * cells + cell] = 0.1f;
  }
};

class NotXFeat : public OnePeak {
 public:
  Tensor output() const override { return {8, 4, 150, true}; }
};

TEST(Landmarks, ExtractorMapsKeypointsBackToTheImage) {
  FeatureExtractor extractor(std::make_unique<OnePeak>());
  // A landscape 64 x 32 image turned 90 degrees upright fills the portrait
  // 32 x 64 input exactly; the peak, at input (13, 26), comes back in the
  // image's own pixels.
  std::vector<std::uint8_t> rgb(64 * 32 * 3, 128);
  const ImageView image{rgb.data(), 64, 32, ImageView::Format::Rgb8, 0};
  const auto f = extractor.extract(image, 90);
  ASSERT_EQ(f.size(), 1u);
  EXPECT_NEAR(f.points[0].x(), 26.0f, 1e-4);
  EXPECT_NEAR(f.points[0].y(), 18.0f, 1e-4);
  float norm = 0;
  for (int d = 0; d < kDescriptorSize; ++d) {
    norm += f.descriptor(0)[d] * f.descriptor(0)[d];
  }
  EXPECT_NEAR(norm, 1.0f, 1e-5);

  // Not XFeat's shape: refused.
  EXPECT_THROW(FeatureExtractor{std::make_unique<NotXFeat>()}, std::invalid_argument);
}

}  // namespace
}  // namespace vg

namespace vg {
namespace {

// yard6 (2026-12-10): one keyframe off doesn't fail a good capture.
TEST(Landmarks, SelfCheckToleratesOneStrayKeyframe) {
  const Wall wall;
  auto l = captured(wall);
  ASSERT_GE(l.keyframes.size(), 5u);
  for (auto& p : l.keyframes[2].world) {
    p.x() += 1.0f;  // Its points 1 m east of where they are.
  }
  const auto check = check_landmark(l);
  EXPECT_TRUE(check.ok) << check.why;
  EXPECT_LT(check.median_m, 0.05);
  // Each off by its own amount: they don't agree.
  for (std::size_t k = 0; k < l.keyframes.size(); ++k) {
    for (auto& p : l.keyframes[k].world) {
      p.x() += 0.6f * static_cast<float>(k);
    }
  }
  EXPECT_FALSE(check_landmark(l).ok);
}

}  // namespace
}  // namespace vg
