#pragma once

// A seeded site's frost dates (day zero, D4): NOAA NCEI's U.S. Climate Normals 1991-2020,
// the freeze probabilities of the weather stations near the site.
//
// NCEI gives each station's last spring and first fall freeze dates at 36, 32, 28 and 24 °F,
// each at 10, 20 ... 90 percent, the growing season's length between them, and the chance
// of a year reaching each temperature at all. Stations a few kilometres apart can differ by
// weeks (a frost pocket, a river valley), so the site gets the median of the stations near
// it, and the stations themselves to show the spread.
//
// The app fetches the 1-degree cell round the site from vg's static copy
// (frost/<release>/cells/{floor(lat)}/{floor(lon)}.json.gz, unzipped; docs/formats.md,
// "Frost-date cell"); a cell holds the stations of its own degree and the eight round it.
// It passes it to the seed (--frost); the seed keeps it as layers/public/input/frost.json
// and writes layers/public/frost.json (save_site_frost). vg_core never fetches.

#include <array>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "vg_core/public_data.hpp"

namespace vg {

namespace public_file {
inline constexpr const char* kFrost = "frost.json";
inline constexpr const char* kInputFrost = "frost.json";  // In input/: the stations' cell.
}  // namespace public_file

// The freeze thresholds (°F, as NCEI names them) and the percents of each date.
inline constexpr std::array<const char*, 4> kFrostThresholds = {"36", "32", "28", "24"};
inline constexpr std::array<int, 9> kFrostPercents = {10, 20, 30, 40, 50, 60, 70, 80, 90};

// Days of a non-leap year, 1 = January 1. A last spring freeze before the new year is 0 or
// less; a first fall freeze after it is more than 365. Empty where NCEI gives none: frost
// can come in any month, or never comes (FrostStation::occurs tells which).
using FrostDays = std::array<std::optional<int>, kFrostPercents.size()>;

struct FrostStation {
  std::string id;    // GHCN-Daily's, e.g. "USW00094823".
  std::string name;  // e.g. "PITTSBURGH INTL AP, PA US".
  double latitude = 0.0, longitude = 0.0;
  std::optional<double> elevation_m;
  // Per threshold ("36", "32", "28", "24"):
  std::map<std::string, std::optional<double>> occurs;  // % of years reaching it.
  std::map<std::string, FrostDays> last;    // [k]: a kFrostPercents[k]% chance of a freeze
                                            // at or below it on or after that day.
  std::map<std::string, FrostDays> first;   // [k]: a kFrostPercents[k]% chance of one on or
                                            // before that day.
  std::map<std::string, FrostDays> season;  // Days between them, at kFrostPercents[k]%.
};

// Reads a cell (docs/formats.md, "Frost-date cell"). Throws std::runtime_error if it can't.
std::vector<FrostStation> load_frost_cell(const std::filesystem::path& path);

// The stations used and the site's frost dates: each value the median of the stations'
// (empty where most of them have none).
struct SiteFrost {
  struct Used {
    FrostStation station;
    double distance_km = 0.0;
  };
  std::vector<Used> stations;  // Nearest first.
  double within_km = 0.0;      // How far they were looked for.
  std::map<std::string, std::optional<double>> occurs;
  std::map<std::string, FrostDays> last, first, season;
};

// The frost dates at (latitude, longitude): from the (up to) five stations nearest it
// within 40 km, or else the nearest within 100 km; none if no station is that close.
std::optional<SiteFrost> site_frost(const std::vector<FrostStation>& stations, double latitude,
                                    double longitude);

// Writes dir/frost.json: the stations, the dates, and the attribution (source is
// noaa_normals_dataset(), public_data.hpp, as the seed was given it).
void save_site_frost(const std::filesystem::path& dir, const SiteFrost& frost,
                     const PublicDataset& source);

}  // namespace vg
