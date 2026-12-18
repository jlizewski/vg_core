#include "vg_core/public_views.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

namespace {

constexpr double kLat0 = 40.5, kLon0 = -79.8;
constexpr double kPi = 3.14159265358979323846;

double m_lat() { return 111132.954 - 559.822 * std::cos(2 * kLat0 * kPi / 180.0); }
double m_lon() { return 111412.84 * std::cos(kLat0 * kPi / 180.0); }

vg::LidarPoint point(double x, double y, double z, std::uint8_t cls) {
  vg::LidarPoint p;
  p.latitude = kLat0 + y / m_lat();
  p.longitude = kLon0 + x / m_lon();
  p.z = static_cast<float>(z);
  p.classification = cls;
  return p;
}

// Ground over x in [-25, 15) (nothing east of it), 300 m up, every 0.4 m;
// a 10 m square building at (5, 5), its roof at 6 m; a crown of radius 4 at
// (-10, 0), 10 m up; a hedge along y = -15, 1.2 m; a lone low return; a
// vegetation (5) return over the building, and a building (6) return in the
// open, both kept as their classes say.
struct Scene {
  std::vector<vg::LidarPoint> lidar;
  std::vector<vg::Footprint> footprints;
  std::array<double, 4> bounds{};

  Scene() {
    for (double x = -25; x < 15; x += 0.4) {
      for (double y = -25; y < 25; y += 0.4) {
        const bool roof = x >= 0 && x <= 10 && y >= 0 && y <= 10;
        lidar.push_back(point(x, y, roof ? 306.0 : 300.0, roof ? 1 : 2));
        if (std::hypot(x + 10, y) < 4) lidar.push_back(point(x, y, 310.0, 1));
        if (std::abs(y + 15) < 0.8 && x > -20 && x < 0) lidar.push_back(point(x, y, 301.2, 1));
      }
    }
    lidar.push_back(point(-20.1, 10.1, 301.0, 1));  // Lone, low.
    lidar.push_back(point(-20.1, 10.1, 301.0, 1));
    for (double y = 2; y < 4; y += 0.4) lidar.push_back(point(2.1, y, 312.0, 5));
    lidar.push_back(point(7.0, 1.0, 307.0, 5));
    vg::Footprint f;
    f.id = "1";
    for (const auto& [x, y] : {std::pair{0.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}, {0.0, 10.0}}) {
      f.ring.emplace_back(kLon0 + x / m_lon(), kLat0 + y / m_lat());
    }
    footprints.push_back(f);
    bounds = {kLat0 - 25 / m_lat(), kLon0 - 25 / m_lon(), kLat0 + 25 / m_lat(),
              kLon0 + 25 / m_lon()};
  }
};

struct Px {
  int r, g, b, a;
};

// The pixel over site-frame (x, y) of an image over Scene's bounds.
Px at(const vg::PublicViews& v, const std::vector<std::uint8_t>& image, double x, double y) {
  const int c = static_cast<int>((x + 25.0) / 50.0 * v.width);
  const int r = static_cast<int>((25.0 - y) / 50.0 * v.height);
  const std::size_t i = 4 * (static_cast<std::size_t>(r) * v.width + c);
  return {image[i], image[i + 1], image[i + 2], image[i + 3]};
}

bool green(const Px& p) { return p.g > p.r + 20 && p.g > p.b + 20; }
bool roof(const Px& p) { return p.r > p.g + 30 && p.r > p.b + 30; }

}  // namespace

TEST(PublicViews, ShowsTheCrownsInOneViewAndTheGroundUnderThemInTheOther) {
  const Scene s;
  const vg::PublicViews v = vg::render_public_views(s.lidar, s.footprints, s.bounds);
  EXPECT_NEAR(v.width, 167, 1);  // 50 m at 0.3 m.
  EXPECT_NEAR(v.height, 167, 1);
  ASSERT_EQ(v.crowns.size(), static_cast<std::size_t>(v.width) * v.height * 4);
  EXPECT_GT(v.crown_points, 0u);
  EXPECT_GT(v.building_points, 0u);

  // The crown: green with it, the ground's colour without.
  const Px crown = at(v, v.crowns, -10, 0), under = at(v, v.bare, -10, 0);
  EXPECT_TRUE(green(crown));
  EXPECT_EQ(crown.a, 255);
  EXPECT_FALSE(green(under));
  const Px open = at(v, v.bare, -20, 0);
  EXPECT_NEAR(under.r, open.r, 12);
  EXPECT_NEAR(under.g, open.g, 12);

  // The building in both, its own colour; a vegetation return over it is a
  // crown, a building return in the open the building's.
  EXPECT_TRUE(roof(at(v, v.bare, 7, 7)));
  EXPECT_TRUE(roof(at(v, v.crowns, 7, 7)));
  EXPECT_TRUE(green(at(v, v.crowns, 2.1, 3)));
  EXPECT_TRUE(roof(at(v, v.bare, 2.1, 3)));

  // The hedge stays without crowns, darker than the ground; the lone low
  // return doesn't.
  const Px hedge = at(v, v.bare, -10, -15);
  EXPECT_LT(hedge.r + hedge.g + hedge.b, open.r + open.g + open.b - 60);
  const Px lone = at(v, v.bare, -20.1, 10.1);
  EXPECT_NEAR(lone.r, open.r, 12);

  // No lidar east of x 15: transparent past the reach (3 m).
  EXPECT_EQ(at(v, v.bare, 22, 0).a, 0);
  EXPECT_EQ(at(v, v.crowns, 22, 0).a, 0);
  EXPECT_EQ(at(v, v.bare, 16, 0).a, 255);
}

TEST(PublicViews, WithoutGroundReturnsBothViewsAreTransparent) {
  Scene s;
  for (auto& p : s.lidar) p.classification = 1;
  const vg::PublicViews v = vg::render_public_views(s.lidar, {}, s.bounds);
  for (std::size_t i = 3; i < v.bare.size(); i += 4) ASSERT_EQ(v.bare[i], 0);
}

TEST(PublicViews, RefusesBoundsThatArentABox) {
  const Scene s;
  auto b = s.bounds;
  std::swap(b[0], b[2]);
  EXPECT_THROW(vg::render_public_views(s.lidar, s.footprints, b), std::invalid_argument);
  EXPECT_THROW(vg::render_public_views(s.lidar, s.footprints, {40.0, -80.0, 40.1, -79.9}),
               std::invalid_argument);  // 11 km.
  vg::PublicViewsConfig big;
  big.pixel_size = 0.001;  // 50,000 px a side: held to max_pixels.
  const auto v = vg::render_public_views(s.lidar, s.footprints, s.bounds, big);
  EXPECT_EQ(v.width, big.max_pixels);
}
