#include "vg_core/public_colours.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

namespace {

vg::PublicTree tree(double x, double y, double radius) {
  vg::PublicTree t;
  t.top = {x, y};
  t.radius = radius;
  t.height = 5.0;
  return t;
}

// A 20 m image of lawn with a pink crown at (5, 5) and an olive one at
// (-5, -5), drawn (shift_east, shift_north) off where they are.
vg::SiteImage image(double shift_east, double shift_north) {
  vg::SiteImage im;
  im.x0 = -10;
  im.x1 = 10;
  im.y0 = -10;
  im.y1 = 10;
  im.width = 80;
  im.height = 80;
  im.pixels.resize(80 * 80 * 3);
  for (int v = 0; v < 80; ++v) {
    for (int u = 0; u < 80; ++u) {
      const double x = -10 + (u + 0.5) * 0.25 + shift_east;
      const double y = 10 - (v + 0.5) * 0.25 + shift_north;
      std::uint8_t c[3] = {90, 130, 60};  // Lawn.
      if (std::hypot(x - 5, y - 5) < 2.0) {
        c[0] = 192;  // Pink, in bloom.
        c[1] = 152;
        c[2] = 159;
      } else if (std::hypot(x + 5, y + 5) < 3.0) {
        c[0] = 105;  // Olive.
        c[1] = 101;
        c[2] = 79;
      }
      for (int k = 0; k < 3; ++k) {
        im.pixels[(static_cast<std::size_t>(v) * 80 + static_cast<std::size_t>(u)) * 3 +
                  static_cast<std::size_t>(k)] = c[k];
      }
    }
  }
  return im;
}

}  // namespace

TEST(PublicTreeColours, TakesEachCrownsColourAndMarksThoseThatArentGreen) {
  vg::PublicLayers layers;
  layers.trees = {tree(5, 5, 2.5), tree(-5, -5, 3.5), tree(40, 40, 3.0)};
  const auto colours = vg::public_tree_colours(layers, image(1.5, -1.0), 1.5, -1.0);
  ASSERT_EQ(colours.size(), 3u);
  ASSERT_TRUE(colours[0].has_colour);
  EXPECT_NEAR(colours[0].red, 192 / 255.0, 0.01);
  EXPECT_NEAR(colours[0].blue, 159 / 255.0, 0.01);
  EXPECT_TRUE(colours[0].distinct);
  ASSERT_TRUE(colours[1].has_colour);
  EXPECT_NEAR(colours[1].green, 101 / 255.0, 0.01);
  EXPECT_FALSE(colours[1].distinct);    // Olive is one of the greens.
  EXPECT_FALSE(colours[2].has_colour);  // Off the image.
  EXPECT_EQ(colours[2].samples, 0);
}

TEST(PublicTreeColours, WithoutTheShiftTheCrownMissesItsColour) {
  vg::PublicLayers layers;
  layers.trees = {tree(5, 5, 2.5)};
  // Drawn 4 m off and not moved back: the samples land on lawn.
  const auto colours = vg::public_tree_colours(layers, image(4.0, 0.0), 0.0, 0.0);
  ASSERT_TRUE(colours[0].has_colour);
  EXPECT_FALSE(colours[0].distinct);
}

TEST(PublicTreeColours, RefusesAnImageWithoutPixels) {
  vg::PublicLayers layers;
  vg::SiteImage im = image(0, 0);
  im.pixels.pop_back();
  EXPECT_THROW(vg::public_tree_colours(layers, im, 0, 0), std::invalid_argument);
}
