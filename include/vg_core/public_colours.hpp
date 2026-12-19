#pragma once

// The trees' colours in the aerial image (docs/design/day-zero.md, "D3, tree
// colours"; experiment 17, part 4): each crown's median colour inside the
// middle of its lidar outline, and whether it stands out from the greens, as
// a red maple does, or a dogwood in bloom.
//
// The colour is the image's, on the day it was taken (NAIP's: one day a few
// years back, often in spring), so a crown in bloom then shows its bloom. Show
// it with the image's date.

#include <filesystem>
#include <vector>

#include "vg_core/public_data.hpp"
#include "vg_core/public_paved.hpp"

namespace vg {

namespace public_file {
// tree (trees.csv's row, 1-based), red, green, blue (sRGB, 0-1), samples,
// distinct (1: not green).
inline constexpr const char* kTreeColours = "tree_colours.csv";
}  // namespace public_file

struct PublicTreeColoursConfig {
  double inner_share = 0.7;  // Sample within this share of the crown's radius.
  double step = 0.3;         // m between samples.
  int min_samples = 5;       // Fewer (a crown off the image): no colour.
  // A crown is distinct unless its hue is in [green_hue_min, green_hue_max]
  // degrees (greens and olives) or it's nearly grey (saturation, HLS, under
  // min_saturation).
  double green_hue_min = 40.0;
  double green_hue_max = 170.0;
  double min_saturation = 0.18;
};

struct PublicTreeColour {
  bool has_colour = false;                      // False: too little of the crown on the image.
  float red = 0.0f, green = 0.0f, blue = 0.0f;  // sRGB, 0-1.
  int samples = 0;
  bool distinct = false;
};

// The colour of each of layers.trees in image (colour: red, green, blue),
// with the image moved (shift_east, shift_north) m onto the footprints, as
// PublicPaved's shift. Throws std::invalid_argument for an image with no
// pixels or an empty extent.
std::vector<PublicTreeColour> public_tree_colours(const PublicLayers& layers,
                                                  const SiteImage& image, double shift_east,
                                                  double shift_north,
                                                  const PublicTreeColoursConfig& config = {});

// Writes kTreeColours into dir (a seeded site's layers/public/), one row a
// tree; load_public_layers reads it into the trees.
void save_public_tree_colours(const std::filesystem::path& dir,
                              const std::vector<PublicTreeColour>& colours);

}  // namespace vg
