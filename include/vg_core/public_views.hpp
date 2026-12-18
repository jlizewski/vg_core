#pragma once

// Views of the lidar to draw a yard's boundary over, beside the aerial image:
// the surface with the tree crowns, and without them (the ground, the
// buildings, and what's low: hedges, fences, sheds), hillshaded and tinted.
// An aerial image hides the yard under its trees; these show the ground's
// shape there (docs/design/day-zero.md, "D3, the views to draw over").
//
// Each view is an RGBA image, north up in Web Mercator over the same bounds
// as the aerial image, so the app draws either one in its place. Pixels with
// no lidar near them are transparent. vg_core/io/public_views_io.hpp writes
// them as PNGs; a seed with an image keeps them beside it.

#include <array>
#include <cstdint>
#include <vector>

#include "vg_core/public_data.hpp"

namespace vg {

// The views' files, in out_dir or a seeded site's layers/public/.
namespace public_file {
inline constexpr const char* kViewCrowns = "lidar_crowns.png";
inline constexpr const char* kViewBare = "lidar_bare.png";
}  // namespace public_file

struct PublicViewsConfig {
  double cell_size = 0.5;   // The surfaces' grid, m.
  double pixel_size = 0.3;  // The images' pixels, m (NAIP's export is 0.3 m).
  int max_pixels = 2048;    // A side's pixels at most (the pixels grow past it).
  // Heights shaded this many times steeper, so a yard's banks and steps show.
  double exaggeration = 2.0;
  double light_azimuth_deg = 315.0;  // Light from the northwest, as maps do.
  double light_elevation_deg = 45.0;
  // A return this near a footprint (m) is the building's; lidar classed
  // building (6) is the building's anywhere.
  double building_margin = 1.0;
  // Returns lower than this over the ground (m) stay in the view without
  // crowns: hedges, fences, sheds and cars are landmarks too.
  double low_height = 2.5;
  // Cells farther than this (m) from any return have no data: transparent.
  double reach = 3.0;
};

struct PublicViews {
  int width = 0, height = 0;
  std::vector<std::uint8_t> crowns;  // RGBA, row 0 north.
  std::vector<std::uint8_t> bare;
  std::size_t points = 0;  // Returns within the bounds.
  std::size_t crown_points = 0;
  std::size_t building_points = 0;
};

// Renders the views over bounds (south, west, north, east; WGS84 degrees).
// Throws std::invalid_argument for bounds that aren't a box, or past 2 km.
PublicViews render_public_views(const std::vector<LidarPoint>& lidar,
                                const std::vector<Footprint>& footprints,
                                const std::array<double, 4>& bounds,
                                const PublicViewsConfig& config = {});

}  // namespace vg
