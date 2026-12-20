#pragma once

// A seeded site's hardiness zone (day zero, D3): the 2023 USDA Plant Hardiness Zone Map's
// grid (PRISM Climate Group, Oregon State University, for USDA-ARS) at the site's anchor.
// The grid gives each 30-arc-second cell's mean annual extreme minimum temperature (°F,
// 1991-2020); the zone follows from it as USDA defines them.
//
// The app fetches the grid's 1-degree tile round the site from vg's static copy
// (zones/<release>/cells/{floor(lat)}/{floor(lon)}.json.gz, unzipped; docs/formats.md) and
// passes it to the seed (--zone). The seed keeps it as layers/public/input/zone.json and
// writes layers/public/zone.json (save_hardiness_zone). vg_core never fetches.

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "vg_core/public_data.hpp"

namespace vg {

namespace public_file {
inline constexpr const char* kZone = "zone.json";
inline constexpr const char* kInputZone = "zone.json";  // In input/: the grid's tile.
}  // namespace public_file

// A tile of the grid: cells of `cell` degrees from (x0, y0) (west and south edges), row 0
// the southmost, west to east; NaN where the grid has no value (water, past the coast).
struct HardinessGrid {
  double x0 = 0.0, y0 = 0.0, cell = 0.0;
  int width = 0, height = 0;
  std::vector<double> values;  // °F.
};

// Reads a tile (docs/formats.md, "Hardiness zone tile"). Throws std::runtime_error if it
// can't.
HardinessGrid load_hardiness_grid(const std::filesystem::path& path);

// The mean annual extreme minimum (°F) at (latitude, longitude): the grid's cell there,
// else the nearest cell with a value within two cells (a site on the coast); none if there
// is none (off the tile, or open water).
std::optional<double> hardiness_low_at(const HardinessGrid& grid, double latitude,
                                       double longitude);

struct HardinessZone {
  std::string zone;            // e.g. "6b".
  double extreme_low_f = 0.0;  // The grid's value.
  double low_f = 0.0;          // The zone's range, °F: [low_f, high_f).
  double high_f = 0.0;
};

// USDA's zones: 1a from -60 °F, each zone 10 °F, a and b its colder and warmer halves,
// up to 13b (65 to 70 °F). Colder or warmer than that is held to 1a or 13b.
HardinessZone hardiness_zone(double extreme_low_f);

// Writes dir/zone.json: the zone, its value and range, and the attribution (source is
// usda_hardiness_dataset(), public_data.hpp, as the seed was given it).
void save_hardiness_zone(const std::filesystem::path& dir, const HardinessZone& zone,
                         const PublicDataset& source);

}  // namespace vg
