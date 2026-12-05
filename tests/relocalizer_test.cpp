#include "vg_core/relocalizer.hpp"

#include <gtest/gtest.h>

namespace vg {
namespace {

constexpr double kPi = 3.14159265358979323846;

// A try whose best fit is at (x, 0) turned yaw_deg; good: it fits well and
// beats its rivals; otherwise an ambiguous fit (rival ratio 1.02).
RelocalizationTry try_at(double x, double yaw_deg, bool good) {
  RelocalizationTry t;
  t.result.reference_from_map.translation = Eigen::Vector3d(x, 0, 0);
  t.result.reference_from_map.yaw = yaw_deg * kPi / 180.0;
  t.result.overlap = 0.95;
  t.result.inliers_30cm = 0.85;
  t.result.rival_ratio = good ? 1.15 : 1.02;
  t.result.accepted = false;  // The site's own checks (1.3x) needn't pass.
  return t;
}

TEST(RelocalizerTest, PlacementsAgreeWithinADistanceAndATurn) {
  MapTransform a;
  MapTransform b;
  b.translation = Eigen::Vector3d(0.3, 0.3, 5.0);  // Height doesn't count.
  b.yaw = 2.0 * kPi / 180.0;
  EXPECT_TRUE(placements_agree(a, b, 0.5, 3.0));
  EXPECT_FALSE(placements_agree(a, b, 0.4, 3.0));
  EXPECT_FALSE(placements_agree(a, b, 0.5, 1.0));
  // Across the wrap: 179 and -179 degrees are 2 apart.
  a.yaw = 179.0 * kPi / 180.0;
  b.yaw = -179.0 * kPi / 180.0;
  b.translation = Eigen::Vector3d::Zero();
  EXPECT_TRUE(placements_agree(a, b, 0.5, 3.0));
}

TEST(RelocalizerTest, APlacementIsClearOnceGoodFitsInARowAgree) {
  RelocalizationConfig config;  // Two tries in a row, 0.5 m, 3 degrees.
  std::vector<RelocalizationTry> tries;
  tries.push_back(try_at(0.0, 0.0, true));
  EXPECT_FALSE(clear_placement(tries, config));  // One try isn't enough.
  tries.push_back(try_at(2.5, 0.0, true));       // Good, but elsewhere.
  EXPECT_FALSE(clear_placement(tries, config));
  tries.push_back(try_at(2.7, 1.0, false));      // Agrees, but ambiguous.
  EXPECT_FALSE(clear_placement(tries, config));
  tries.push_back(try_at(2.6, 1.0, true));
  EXPECT_FALSE(clear_placement(tries, config));  // The one before was ambiguous.
  tries.push_back(try_at(2.8, 0.5, true));
  const auto clear = clear_placement(tries, config);
  ASSERT_TRUE(clear);
  EXPECT_DOUBLE_EQ(clear->translation.x(), 2.8);  // The latest.

  config.agree_tries = 3;
  EXPECT_FALSE(clear_placement(tries, config));  // Only two accepted in a row.
  config.agree_tries = 1;
  EXPECT_TRUE(clear_placement(tries, config));  // One good try.

  // A fit lining up too little of the live map isn't good, however it agrees.
  config.agree_tries = 2;
  tries.back().result.inliers_30cm = 0.6;
  EXPECT_FALSE(clear_placement(tries, config));
}

}  // namespace
}  // namespace vg
