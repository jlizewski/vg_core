#pragma once

// Paved ground from public data: driveways, streets, patios, paths, where no
// one plants (docs/design/day-zero.md, "D3, paved ground"; experiment 18).
//
// NAIP's near-infrared band tells plants from what isn't one: plants reflect
// it strongly and red weakly, pavement about evenly. Its vegetation index
// NDVI = (NIR - red) / (NIR + red) is 0.25 or more on yard10's lawns and
// trees, shade included, and 0.00-0.07 on asphalt, concrete and pavers.
// Roofs read low too, so the footprints and the lidar keep them out: a cell
// is paved where the image sees no plant, it's bright enough to be seen, it
// isn't by a footprint, and the lidar has no canopy over it. Trees in bloom
// read low as well (yard10's dogwood, pink in NAIP's May image): the lidar's
// canopy keeps them out too.
//
// The image sits a few meters off the footprints (NAIP's placement, roofs
// leaning): it is shifted onto them first, where its roofs contrast most
// with the ground just around them.
//
// What it misses: pavement under leaves (the image sees the leaves). What it
// takes for paved: anything bare and bright, as a trampoline, a bare path or
// a pale bed of gravel; dark soil and mulch mostly stay out. The user fixes
// the rest.

#include <cstdint>
#include <filesystem>
#include <vector>

#include "vg_core/height_map.hpp"
#include "vg_core/public_data.hpp"

namespace vg {

namespace public_file {
// The infrared image as given (input/infrared.<ext>): NAIP's bands near
// infrared, red and green as the image's red, green and blue.
inline constexpr const char* kInputInfrared = "infrared";
// 1 paved, 0 not, no data off the image (a grid over the seeded square).
inline constexpr const char* kPaved = "paved.asc";
// How it was made: settings, the image's shift, counts.
inline constexpr const char* kPavedInfo = "paved.json";
}  // namespace public_file

// A decoded image of the site from above, north up, covering x0..x1 and y0..y1
// of the site frame (m), as PublicImagery's extent: 3 bytes a pixel.
struct SiteImage {
  int width = 0, height = 0;
  std::vector<std::uint8_t> pixels;  // Row 0 north.
  double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;
};
// The infrared image: its 3 bytes are near infrared, red and green.
using InfraredImage = SiteImage;

struct PublicPavedConfig {
  double cell_size = 0.5;        // m; NAIP is 0.6 m.
  double max_ndvi = 0.12;        // Under this, no plant.
  double min_brightness = 0.25;  // Of red and green, 0-1: deep shade is left out.
  // A footprint and this much round it is the building's, not paved (m).
  double building_clearance = 1.0;
  double min_area = 4.0;  // m^2; smaller patches are dropped.
  // The image's shift onto the footprints: searched this far each way (m),
  // in steps of shift_step. Without at least min_roof_area of footprints on
  // the image, or a contrast under min_contrast, it isn't shifted.
  double max_shift = 6.0;
  double shift_step = 0.5;
  double min_roof_area = 50.0;  // m^2.
  double min_contrast = 0.05;   // NDVI round the roofs minus on them.
};

struct PublicPaved {
  // Over the seeded square (the ground grid's extent) at config.cell_size:
  // 1 paved, 0 not, NaN off the image.
  HeightMap grid;
  // How far the image was moved onto the footprints (m): what it shows at
  // (x, y) is at (x + shift_east, y + shift_north).
  double shift_east = 0.0, shift_north = 0.0;
  double contrast = 0.0;  // NDVI round the roofs minus on them, at that shift.
  bool shifted = false;   // False: not enough roofs or contrast to place it.
  double area = 0.0;      // Paved, m^2.
  std::size_t patches = 0;
};

// Finds the paved ground over the seeded square. Throws std::invalid_argument
// for an image with no pixels or an empty extent.
PublicPaved find_public_paved(const PublicLayers& layers, const InfraredImage& image,
                              const PublicPavedConfig& config = {});

// Writes kPaved and kPavedInfo into dir (a seeded site's layers/public/).
void save_public_paved(const std::filesystem::path& dir, const PublicPaved& paved,
                       const PublicPavedConfig& config);

}  // namespace vg
