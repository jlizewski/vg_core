#include "vg_core/public_paved.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace {

// A 40 m square yard: lawn, a 10 x 8 m roof, a 4 m wide driveway down the
// east side, a tree in pink bloom, and a 1 m speck of concrete.
struct Yard {
  vg::PublicLayers layers;
  vg::InfraredImage image;
};

bool on_roof(double x, double y) { return x > -5 && x < 5 && y > 2 && y < 10; }
bool on_drive(double x, double y) { return x > 8 && x < 12 && y > -16 && y < 4; }
bool in_tree(double x, double y) { return std::hypot(x + 12, y + 12) < 2.5; }
bool on_speck(double x, double y) { return x > -16 && x < -15 && y > 12 && y < 13; }

// The image is placed (shift_east, shift_north) off: what it shows at (x, y)
// is really at (x + shift_east, y + shift_north).
Yard make_yard(double shift_east, double shift_north, bool with_roof = true) {
  Yard yard;
  auto grid = [](float value) {
    vg::HeightMap m;
    m.origin = {-20.0, -20.0};
    m.cell_size = 1.0;
    m.width = 40;
    m.height = 40;
    m.heights.assign(1600, value);
    return m;
  };
  const float nan = std::numeric_limits<float>::quiet_NaN();
  yard.layers.ground = grid(0.0f);
  yard.layers.canopy_top = grid(nan);
  yard.layers.canopy_through = grid(nan);
  for (int y = 0; y < 40; ++y) {
    for (int x = 0; x < 40; ++x) {
      if (in_tree(x - 20 + 0.5, y - 20 + 0.5)) {
        yard.layers.canopy_top.heights[static_cast<std::size_t>(y * 40 + x)] = 6.0f;
        yard.layers.canopy_through.heights[static_cast<std::size_t>(y * 40 + x)] = 0.6f;
      }
    }
  }
  if (with_roof) {
    vg::PublicBuilding b;
    b.outline = {{-5, 2}, {5, 2}, {5, 10}, {-5, 10}};
    yard.layers.buildings.push_back(b);
  }
  auto& im = yard.image;
  im.x0 = -20;
  im.x1 = 20;
  im.y0 = -20;
  im.y1 = 20;
  im.width = 160;
  im.height = 160;
  im.pixels.resize(160 * 160 * 3);
  for (int v = 0; v < 160; ++v) {
    for (int u = 0; u < 160; ++u) {
      const double x = -20 + (u + 0.5) * 0.25 + shift_east;
      const double y = 20 - (v + 0.5) * 0.25 + shift_north;
      std::uint8_t nir = 200, red = 60, green = 90;  // Lawn.
      if (on_roof(x, y)) {
        nir = red = green = 120;
      } else if (on_drive(x, y) || on_speck(x, y)) {
        nir = 170;
        red = green = 165;
      } else if (in_tree(x, y)) {
        nir = 150;  // Blossom: no plant to the index.
        red = 180;
        green = 120;
      }
      const std::size_t i = (static_cast<std::size_t>(v) * 160 + static_cast<std::size_t>(u)) * 3;
      im.pixels[i] = nir;
      im.pixels[i + 1] = red;
      im.pixels[i + 2] = green;
    }
  }
  return yard;
}

float cell(const vg::PublicPaved& p, double x, double y) {
  const int ix = static_cast<int>(std::floor((x - p.grid.origin.x()) / p.grid.cell_size));
  const int iy = static_cast<int>(std::floor((y - p.grid.origin.y()) / p.grid.cell_size));
  return p.grid.at(ix, iy);
}

}  // namespace

TEST(PublicPaved, FindsTheDrivewayAndPlacesTheImageOnTheRoof) {
  const Yard yard = make_yard(2.0, -1.5);
  const vg::PublicPaved paved = vg::find_public_paved(yard.layers, yard.image);
  ASSERT_TRUE(paved.shifted);
  EXPECT_NEAR(paved.shift_east, 2.0, 0.5);
  EXPECT_NEAR(paved.shift_north, -1.5, 0.5);
  EXPECT_GT(paved.contrast, 0.3);
  EXPECT_EQ(paved.grid.cell_size, 0.5);
  EXPECT_EQ(paved.grid.width, 80);
  EXPECT_EQ(cell(paved, 10, -6), 1.0f);       // The driveway.
  EXPECT_EQ(cell(paved, 0, 6), 0.0f);         // The roof.
  EXPECT_EQ(cell(paved, -12, -12), 0.0f);     // The tree in bloom: the lidar's canopy.
  EXPECT_EQ(cell(paved, -15.5, 12.5), 0.0f);  // The speck: under 4 m^2.
  EXPECT_EQ(cell(paved, -10, 0), 0.0f);       // Lawn.
  EXPECT_EQ(paved.patches, 1u);
  EXPECT_NEAR(paved.area, 80.0, 6.0);
}

TEST(PublicPaved, WithoutRoofsTheImageStaysPut) {
  const Yard yard = make_yard(0.0, 0.0, false);
  const vg::PublicPaved paved = vg::find_public_paved(yard.layers, yard.image);
  EXPECT_FALSE(paved.shifted);
  EXPECT_EQ(paved.shift_east, 0.0);
  EXPECT_EQ(cell(paved, 10, -6), 1.0f);
  EXPECT_EQ(cell(paved, 0, 6), 1.0f);  // With no footprint, a grey roof reads as paved.
}

TEST(PublicPaved, OffTheImageIsNoData) {
  Yard yard = make_yard(0.0, 0.0);
  yard.image.x0 = 0.0;  // The image covers the east half only (squeezed).
  const vg::PublicPaved paved = vg::find_public_paved(yard.layers, yard.image);
  EXPECT_TRUE(std::isnan(cell(paved, -10, -10)));
  EXPECT_FALSE(std::isnan(cell(paved, 10, -10)));
}

TEST(PublicPaved, RefusesAnImageWithoutPixels) {
  Yard yard = make_yard(0.0, 0.0);
  yard.image.pixels.clear();
  EXPECT_THROW(vg::find_public_paved(yard.layers, yard.image), std::invalid_argument);
  yard = make_yard(0.0, 0.0);
  yard.image.x1 = yard.image.x0;
  EXPECT_THROW(vg::find_public_paved(yard.layers, yard.image), std::invalid_argument);
}
